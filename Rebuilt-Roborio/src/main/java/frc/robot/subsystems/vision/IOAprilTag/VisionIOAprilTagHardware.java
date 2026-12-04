package frc.robot.subsystems.vision.IOAprilTag;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.Util.RobotRelativeTransform;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.AprilTagAlgorithms;
import frc.robot.subsystems.vision.PoseObservation;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOAprilTag;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class VisionIOAprilTagHardware implements VisionIOAprilTag {

    protected final PhotonCamera camera;

    protected final PhotonPoseEstimator estimator;
    private final String cameraName;
    private Transform3d robotToCamera;

    private final List<Pose3d> aprilTagPoses = new ArrayList<>(4);
    private final List<Pose3d> invalidAprilTagPoses = new ArrayList<>(4);
    private final List<Integer> aprilTagIds = new ArrayList<>(4);
    private final List<Integer> invalidAprilTagIds = new ArrayList<>(4);
    private final List<Pose3d> poses = new ArrayList<>(4);
    private final List<Pose3d> invalidPoses = new ArrayList<>(4);
    private final List<Pose3d> singleTagPoses = new ArrayList<>(4);
    private final List<Pose3d> invalidSingleTagPoses = new ArrayList<>(4);
    private final List<Pose3d> multiTagPoses = new ArrayList<>(4);
    private final List<Pose3d> invalidMultiTagPoses = new ArrayList<>(4);
    private final List<PoseObservation> poseObservations = new ArrayList<>(4);
    private final List<PoseObservation> invalidPoseObservations = new ArrayList<>(4);
    private final List<Double> ambiguities = new ArrayList<>(4);
    private final List<Double> invalidAmbiguities = new ArrayList<>(4);

    private final LoggedTunableNumber tunableForward;
    private final LoggedTunableNumber tunableLeft;
    private final LoggedTunableNumber tunableUp;
    private final LoggedTunableNumber tunableRoll;
    private final LoggedTunableNumber tunablePitch;
    private final LoggedTunableNumber tunableYaw;

    public VisionIOAprilTagHardware(String cameraName, RobotRelativeTransform robotToCamera) {
        this.cameraName = cameraName;
        this.robotToCamera = robotToCamera.getTransform();
        camera = new PhotonCamera(cameraName);

        String prefix = "Vision/" + cameraName + "/";
        tunableForward = new LoggedTunableNumber(
                prefix + "forwardMeters", robotToCamera.forwardPositive().in(Meters));
        tunableLeft = new LoggedTunableNumber(
                prefix + "leftMeters", robotToCamera.leftPositive().in(Meters));
        tunableUp = new LoggedTunableNumber(
                prefix + "upMeters", robotToCamera.upPositive().in(Meters));
        tunableRoll = new LoggedTunableNumber(
                prefix + "rollDegrees", robotToCamera.rollPositive().in(Degrees));
        tunablePitch = new LoggedTunableNumber(
                prefix + "pitchDegrees", robotToCamera.pitchPositive().in(Degrees));
        tunableYaw = new LoggedTunableNumber(
                prefix + "yawDegrees", robotToCamera.yawPositive().in(Degrees));

        estimator = new PhotonPoseEstimator(VisionConstants.kAprilTagLayout, this.robotToCamera);
    }

    @Override
    public String getName() {
        return cameraName;
    }

    @Override
    public Transform3d getRobotToCamera() {
        return robotToCamera;
    }

    @Override
    public void updateInputs(VisionIOAprilTagInputs inputs) {
        LoggedTunableNumber.ifChanged(
                hashCode(),
                () -> {
                    this.robotToCamera = new Transform3d(
                            Meters.of(tunableForward.get()),
                            Meters.of(tunableLeft.get()),
                            Meters.of(tunableUp.get()),
                            new Rotation3d(
                                    Degrees.of(tunableRoll.get()),
                                    Degrees.of(tunablePitch.get()),
                                    Degrees.of(tunableYaw.get())));
                    estimator.setRobotToCameraTransform(this.robotToCamera);
                },
                tunableForward,
                tunableLeft,
                tunableUp,
                tunableRoll,
                tunablePitch,
                tunableYaw);

        // Short-circuit if camera is disconnected — avoids verifyVersion() NT table scanning
        if (!camera.isConnected()) {
            inputs.connected = false;
            inputs.aprilTagPoses = new Pose3d[0];
            inputs.invalidAprilTagPoses = new Pose3d[0];
            inputs.aprilTagIds = new int[0];
            inputs.invalidAprilTagIds = new int[0];
            inputs.poses = new Pose3d[0];
            inputs.invalidPoses = new Pose3d[0];
            inputs.singleTagPoses = new Pose3d[0];
            inputs.invalidSingleTagPoses = new Pose3d[0];
            inputs.multiTagPoses = new Pose3d[0];
            inputs.invalidMultiTagPoses = new Pose3d[0];
            inputs.poseObservations = new PoseObservation[0];
            inputs.invalidPoseObservations = new PoseObservation[0];
            inputs.visionAmbiguity = new double[0];
            inputs.invalidVisionAmbiguity = new double[0];
            return;
        }
        try {
            if (Constants.fullLogging)
                Logger.recordOutput(
                        "Vision/" + getName() + "/cameraPose",
                        new Pose3d(RobotState.getGlobalPose()).plus(robotToCamera));
            List<PhotonPipelineResult> unreadResults = camera.getAllUnreadResults();

            aprilTagPoses.clear();
            invalidAprilTagPoses.clear();
            aprilTagIds.clear();
            invalidAprilTagIds.clear();
            poses.clear();
            invalidPoses.clear();
            singleTagPoses.clear();
            invalidSingleTagPoses.clear();
            multiTagPoses.clear();
            invalidMultiTagPoses.clear();
            poseObservations.clear();
            invalidPoseObservations.clear();
            ambiguities.clear();
            invalidAmbiguities.clear();

            double avgDistance = 0;
            double totalDistance = 0;
            int numTags = 0;

            for (PhotonPipelineResult result : unreadResults) {
                Optional<EstimatedRobotPose> estimatedPoseOptional;

                if (result.getMultiTagResult().isPresent()) {
                    estimatedPoseOptional = estimator.estimateCoprocMultiTagPose(result); // multi tag result
                } else {
                    estimatedPoseOptional = estimator.estimateLowestAmbiguityPose(result); // single tag fallback
                }

                if (estimatedPoseOptional.isEmpty()) continue;

                EstimatedRobotPose estimatedPose = estimatedPoseOptional.get();

                totalDistance = 0;
                numTags = 0;

                for (PhotonTrackedTarget target : result.getTargets()) {
                    Optional<Pose3d> tagPose = VisionConstants.kAprilTagLayout.getTagPose(target.getFiducialId());
                    if (tagPose.isEmpty()) {
                        continue;
                    }
                    numTags++;
                    totalDistance += tagPose.get()
                            .toPose2d()
                            .getTranslation()
                            .getDistance(estimatedPose.estimatedPose.toPose2d().getTranslation());
                }

                if (numTags <= 0) continue;

                avgDistance = totalDistance / numTags;

                Matrix<N3, N1> stdDevs = AprilTagAlgorithms.getEstimationStdDevs(numTags, avgDistance);

                if (result.getMultiTagResult().isPresent()) {
                    MultiTargetPNPResult multiTagResult =
                            result.getMultiTagResult().get();

                    double[] stdDevArray = stdDevs.getData();

                    PoseObservation observation = new PoseObservation(
                            estimatedPose.estimatedPose,
                            estimatedPose.timestampSeconds,
                            multiTagResult.estimatedPose.ambiguity,
                            multiTagResult.fiducialIDsUsed.get(0),
                            stdDevArray[0],
                            stdDevArray[1],
                            stdDevArray[2]);

                    if (AprilTagAlgorithms.isValidObservation(observation)
                            && avgDistance < VisionConstants.avgDistanceThresholdMeters) {
                        for (PhotonTrackedTarget target : result.getTargets()) {
                            Optional<Pose3d> tagPoseOpt = VisionConstants.kAprilTagLayout.getTagPose(target.fiducialId);
                            if (tagPoseOpt.isPresent()) {
                                aprilTagPoses.add(tagPoseOpt.get());
                                aprilTagIds.add(target.fiducialId);
                            } else {
                                invalidAprilTagIds.add(target.fiducialId);
                            }
                        }
                        poseObservations.add(observation);
                        ambiguities.add(observation.ambiguity());
                        poses.add(observation.robotPose());
                        multiTagPoses.add(observation.robotPose());
                    } else {
                        for (PhotonTrackedTarget target : result.getTargets()) {
                            Optional<Pose3d> tagPoseOpt = VisionConstants.kAprilTagLayout.getTagPose(target.fiducialId);
                            if (tagPoseOpt.isPresent()) {
                                invalidAprilTagPoses.add(tagPoseOpt.get());
                            }
                            invalidAprilTagIds.add(target.fiducialId);
                        }
                        invalidPoseObservations.add(observation);
                        invalidAmbiguities.add(observation.ambiguity());
                        invalidPoses.add(observation.robotPose());
                        invalidMultiTagPoses.add(observation.robotPose());
                    }

                } else if (!result.getTargets().isEmpty()) {
                    PhotonTrackedTarget target = result.getTargets().get(0);

                    double[] stdDevArray = stdDevs.getData();

                    PoseObservation observation = new PoseObservation(
                            estimatedPose.estimatedPose,
                            estimatedPose.timestampSeconds,
                            target.poseAmbiguity,
                            target.fiducialId,
                            stdDevArray[0],
                            stdDevArray[1],
                            stdDevArray[2]);

                    Optional<Pose3d> tagPoseOpt = VisionConstants.kAprilTagLayout.getTagPose(target.fiducialId);
                    if (AprilTagAlgorithms.isValidObservation(observation)
                            && avgDistance < VisionConstants.avgDistanceThresholdMeters) {
                        if (tagPoseOpt.isPresent()) {
                            aprilTagPoses.add(tagPoseOpt.get());
                            aprilTagIds.add(target.fiducialId);
                        } else {
                            invalidAprilTagIds.add(target.fiducialId);
                        }
                        poseObservations.add(observation);
                        poses.add(observation.robotPose());
                        singleTagPoses.add(observation.robotPose());
                    } else {
                        if (tagPoseOpt.isPresent()) {
                            invalidAprilTagPoses.add(tagPoseOpt.get());
                        }
                        invalidAprilTagIds.add(target.fiducialId);
                        invalidPoseObservations.add(observation);
                        invalidAmbiguities.add(observation.ambiguity());
                        invalidPoses.add(observation.robotPose());
                        invalidSingleTagPoses.add(observation.robotPose());
                    }
                }
            }

            inputs.connected = camera.isConnected();
            inputs.aprilTagPoses = aprilTagPoses.toArray(Pose3d[]::new);
            inputs.invalidAprilTagPoses = invalidAprilTagPoses.toArray(Pose3d[]::new);
            inputs.aprilTagIds =
                    aprilTagIds.stream().mapToInt(Integer::intValue).toArray();
            inputs.invalidAprilTagIds =
                    invalidAprilTagIds.stream().mapToInt(Integer::intValue).toArray();
            inputs.poses = poses.toArray(Pose3d[]::new);
            inputs.invalidPoses = invalidPoses.toArray(Pose3d[]::new);
            inputs.singleTagPoses = singleTagPoses.toArray(Pose3d[]::new);
            inputs.invalidSingleTagPoses = invalidSingleTagPoses.toArray(Pose3d[]::new);
            inputs.multiTagPoses = multiTagPoses.toArray(Pose3d[]::new);
            inputs.invalidMultiTagPoses = invalidMultiTagPoses.toArray(Pose3d[]::new);
            inputs.poseObservations = poseObservations.toArray(PoseObservation[]::new);
            inputs.invalidPoseObservations = invalidPoseObservations.toArray(PoseObservation[]::new);
            inputs.visionAmbiguity =
                    ambiguities.stream().mapToDouble(Double::doubleValue).toArray();
            inputs.invalidVisionAmbiguity =
                    invalidAmbiguities.stream().mapToDouble(Double::doubleValue).toArray();
        } catch (Exception e) {
            System.out.println("Error reading " + cameraName + " AprilTag inputs: " + e);
            inputs.connected = false;
            inputs.aprilTagPoses = new Pose3d[0];
            inputs.invalidAprilTagPoses = new Pose3d[0];
            inputs.aprilTagIds = new int[0];
            inputs.invalidAprilTagIds = new int[0];
            inputs.poses = new Pose3d[0];
            inputs.invalidPoses = new Pose3d[0];
            inputs.singleTagPoses = new Pose3d[0];
            inputs.invalidSingleTagPoses = new Pose3d[0];
            inputs.multiTagPoses = new Pose3d[0];
            inputs.invalidMultiTagPoses = new Pose3d[0];
            inputs.poseObservations = new PoseObservation[0];
            inputs.invalidPoseObservations = new PoseObservation[0];
            inputs.visionAmbiguity = new double[0];
            inputs.invalidVisionAmbiguity = new double[0];
        }
    }
}
