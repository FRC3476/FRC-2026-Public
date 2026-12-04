package frc.robot.subsystems.vision.IOObjDetection;

import static edu.wpi.first.units.Units.Meter;
import static edu.wpi.first.units.Units.Radian;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import frc.lib.util.PoseConverters;
import frc.lib.util.Util.RobotRelativeTransform;
import frc.robot.RobotState;
import frc.robot.game_util.FieldUtils;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOObjDetection;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonUtils;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class VisionIOObjDetectionHardware implements VisionIOObjDetection {

    protected final PhotonCamera camera;

    private final String cameraName;
    private final Transform3d robotToCamera;
    private final RobotState robotState;

    private final boolean calculatePoses;

    public VisionIOObjDetectionHardware(
            String cameraName, RobotRelativeTransform robotToCamera, RobotState robotState, boolean calculatePoses) {
        this.cameraName = cameraName;
        this.robotToCamera = robotToCamera.getTransform();
        this.robotState = robotState;
        this.calculatePoses = calculatePoses;
        camera = new PhotonCamera(cameraName);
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
    public void updateInputs(VisionIOObjDetectionInputs inputs) {
        // Short-circuit if camera is disconnected — avoids verifyVersion() NT table scanning
        if (!camera.isConnected()) {
            inputs.connected = false;
            inputs.objectPoses = new Pose3d[0];
            inputs.invalidObjectPoses = new Pose3d[0];
            inputs.objectTxs = new double[0];
            inputs.targetCount = 0;
            inputs.avgTargetArea = 0;
            inputs.maxTargetArea = 0;
            inputs.minTargetArea = 0;
            return;
        }
        try {
            Logger.recordOutput(
                    "Vision/" + getName() + "/cameraPose", new Pose3d(RobotState.getGlobalPose()).plus(robotToCamera));
            List<PhotonPipelineResult> unreadResults =
                    camera.getAllUnreadResults(); // why do they name the latest result as ALL UNREAD??

            List<Pose3d> objectPoses = new ArrayList<>();
            List<Pose3d> invalidObjectPoses = new ArrayList<>();
            List<Double> objectTxs = new ArrayList<>();

            int targetCount = -1; // -1 means no output
            double latestTimestamp = 0;
            double totalTargetArea = 0;
            double maxTargetArea = 0; // minimum value
            double minTargetArea = 100; // maximum value

            for (PhotonPipelineResult result : unreadResults) {
                if (targetCount == -1) {
                    targetCount = 0;
                }
                if (result.getTimestampSeconds() > latestTimestamp) {
                    latestTimestamp = result.getTimestampSeconds();
                    targetCount = 0;
                }
                for (PhotonTrackedTarget target : result.getTargets()) {
                    targetCount++;
                    totalTargetArea += target.area;
                    maxTargetArea = Math.max(target.area, maxTargetArea);
                    minTargetArea = Math.min(target.area, minTargetArea);
                    if (calculatePoses) {
                        double xDistance = PhotonUtils.calculateDistanceToTargetMeters(
                                robotToCamera.getMeasureZ().in(Meter),
                                VisionConstants.fuelRadiusMeters,
                                -robotToCamera.getRotation().getMeasureY().in(Radian),
                                Units.degreesToRadians(target.getPitch()));
                        double distanceToTargetMeters = xDistance / Math.cos(Units.degreesToRadians(target.getYaw()));

                        // Translation3d cameraToObject = new Translation3d(distanceToTargetMeters, 0, 0)
                        //         .rotateBy(new Rotation3d(
                        //                 0,
                        //                 -Units.degreesToRadians(target.getPitch()),
                        //                 -Units.degreesToRadians(target.getYaw())));
                        // Translation2d cameraToObject = new Translation2d(distanceToTargetMeters, 0)
                        //         .rotateBy(new Rotation2d(-Units.degreesToRadians(target.getYaw())));
                        Translation2d cameraToObject = PhotonUtils.estimateCameraToTargetTranslation(
                                distanceToTargetMeters, new Rotation2d(-Units.degreesToRadians(target.getYaw())));
                        Optional<Pose2d> optionalPose = robotState.getFieldToRobot(result.getTimestampSeconds());
                        Pose3d objectPose = new Pose3d(optionalPose
                                        .orElse(RobotState.getGlobalPose())
                                        .plus(PoseConverters.transform3dTo2d(robotToCamera))
                                        .plus(new Transform2d(cameraToObject, Rotation2d.kZero)))
                                .plus(new Transform3d(0, 0, VisionConstants.fuelRadiusMeters, Rotation3d.kZero));
                        // .plus(new Transform3d(cameraToObject, Rotation3d.kZero)));
                        if (FieldUtils.isInsideField(objectPose.toPose2d())) {
                            objectPoses.add(objectPose);
                            objectTxs.add(target.yaw);
                        } else {
                            invalidObjectPoses.add(objectPose);
                        }
                    }
                }
            }

            inputs.connected = camera.isConnected();
            inputs.targetCount = targetCount;

            if (targetCount == 0) {
                inputs.avgTargetArea = 0;
            } else {
                inputs.avgTargetArea = totalTargetArea / targetCount;
            }
            inputs.maxTargetArea = maxTargetArea;
            inputs.minTargetArea = minTargetArea;

            if (!unreadResults.isEmpty()) {
                inputs.objectPoses = objectPoses.toArray(Pose3d[]::new);
                inputs.invalidObjectPoses = invalidObjectPoses.toArray(Pose3d[]::new);
                inputs.objectTxs =
                        objectTxs.stream().mapToDouble(Double::doubleValue).toArray();
            }
        } catch (Exception e) {
            System.out.println("Error reading " + cameraName + " ObjDetection inputs: " + e);
            inputs.connected = false;
            inputs.objectPoses = new Pose3d[0];
            inputs.invalidObjectPoses = new Pose3d[0];
            inputs.targetCount = 0;
            inputs.avgTargetArea = 0;
            inputs.maxTargetArea = 0;
            inputs.minTargetArea = 0;
        }
    }
}
