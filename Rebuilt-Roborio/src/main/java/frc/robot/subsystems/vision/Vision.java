package frc.robot.subsystems.vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.config.ConfigConstants;
import frc.config.RobotConfig.Subsystem;
import frc.lib.util.LoopTimingLogger;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map.Entry;
import java.util.stream.DoubleStream;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.VisionTargetSim;

public class Vision extends SubsystemBase {
    private final RobotState state;
    private final Drive drive;
    private final FuelTracker fuelTracker;

    public static record AprilTagCamera(
            VisionIOAprilTag io, VisionIOAprilTagInputsAutoLogged inputs, Alert disconnectedAlert) {}

    public static record ObjDetectionCamera(
            VisionIOObjDetection io,
            VisionIOObjDetectionInputsAutoLogged inputs,
            Alert disconnectedAlert,
            boolean calculatePoses) {}

    private final List<AprilTagCamera> aprilTagCameras = new ArrayList<>();

    private final ObjDetectionCamera objDetectionCamera;

    private final ObjDetectionCamera hopperCamera;

    private Debouncer fuelCountDebouncer = new Debouncer(0.1, DebounceType.kFalling);

    private boolean useVision = true;

    private List<Pose3d> objectPoses = new ArrayList<>();
    private List<Double> objectTxs = new ArrayList<>();

    private Pose3d[] simPoses = new Pose3d[90];

    private List<Integer> validIds = new ArrayList<>();
    private List<Integer> rejectedIds = new ArrayList<>();
    private List<PoseObservation> validPoseObservations = new ArrayList<>();
    private List<PoseObservation> rejectedPoseObservations = new ArrayList<>();
    private List<Pose3d> validPoses = new ArrayList<>();
    private List<Pose3d> rejectedPoses = new ArrayList<>();
    private List<Pose3d> validAprilTagPoses = new ArrayList<>();
    private List<Pose3d> rejectedAprilTagPoses = new ArrayList<>();

    private String loggingPrefixObjDetectionCamera;
    private String loggingPrefixHopperCamera;
    private String[] loggingPrefixAprilTagCameras;

    private int fuelInHopper = 0;

    public Vision(
            RobotState state,
            Drive drive,
            VisionIOAprilTag[] aprilTagIOs,
            VisionIOObjDetection objDetectionIO,
            VisionIOObjDetection hopperCamIO) {
        this.state = state;
        this.drive = drive;
        fuelTracker = new FuelTracker(() -> objectPoses, () -> objectTxs);
        // SmartDashboard.putData("Objects", PoseArray.fromPose3ds(() -> fuelTracker.getObjectPosesArrayList()));

        VisionConstants.aprilTagSim.ifPresent(visionSim -> visionSim.addAprilTags(VisionConstants.kAprilTagLayout));

        VisionTargetSim[] visionTargets = new VisionTargetSim[90];

        double minx = 5;
        double maxx = 12;
        double miny = 0;
        double maxy = 3;

        for (int i = 0; i < 60; i++) {
            visionTargets[i] = (new VisionTargetSim(
                    new Pose3d(
                            Math.random() * (maxx - minx + 1) + minx,
                            Math.random() * (maxy - miny + 1) + miny,
                            VisionConstants.fuelRadiusMeters,
                            Rotation3d.kZero),
                    VisionConstants.fuelModel));
        }

        for (int i = 60; i < 90; i++) {
            visionTargets[i] = (new VisionTargetSim(
                    new Pose3d(
                            Math.random() * (6 - minx + 1) + minx,
                            Math.random() * (1 - miny + 1) + miny,
                            VisionConstants.fuelRadiusMeters,
                            Rotation3d.kZero),
                    VisionConstants.fuelModel));
        }

        int index = 0;
        for (VisionTargetSim visionTarget : visionTargets) {
            simPoses[index] = visionTarget.getPose();
            index++;
        }

        VisionConstants.objDetectionSim.ifPresent(visionSim -> {
            visionSim.addVisionTargets(visionTargets);
        });

        objDetectionCamera = new ObjDetectionCamera(
                objDetectionIO,
                new VisionIOObjDetectionInputsAutoLogged(),
                new Alert(objDetectionIO.getName() + " disconnected", AlertType.kWarning),
                true);
        loggingPrefixObjDetectionCamera = "Vision/" + objDetectionIO.getName();

        hopperCamera = new ObjDetectionCamera(
                hopperCamIO,
                new VisionIOObjDetectionInputsAutoLogged(),
                new Alert(hopperCamIO.getName() + " disconnected", AlertType.kWarning),
                false);
        loggingPrefixHopperCamera = "Vision/" + hopperCamIO.getName();

        loggingPrefixAprilTagCameras = new String[aprilTagIOs.length];
        for (int i = 0; i < aprilTagIOs.length; i++) {
            VisionIOAprilTag aprilTagIO = aprilTagIOs[i];
            loggingPrefixAprilTagCameras[i] = "Vision/" + aprilTagIO.getName();
            aprilTagCameras.add(new AprilTagCamera(
                    aprilTagIO,
                    new VisionIOAprilTagInputsAutoLogged(),
                    new Alert(aprilTagIO.getName() + " disconnected", AlertType.kWarning)));
        }
    }

    @Override
    public void simulationPeriodic() {
        VisionConstants.aprilTagSim.ifPresent(visionSim -> {
            visionSim.update(RobotState.getGlobalPose());
        });
        VisionConstants.objDetectionSim.ifPresent(visionSim -> {
            visionSim.update(RobotState.getGlobalPose());
        });
        Logger.recordOutput("Vision/VisionTargetSim", simPoses);
    }

    @Override
    public void periodic() {

        if (!useVision) {
            Logger.recordOutput("Vision/usingVision", false);
            return;
        }

        Logger.recordOutput("Vision/usingVision", true);

        objectPoses.clear();
        objectTxs.clear();
        validIds.clear();
        rejectedIds.clear();
        validPoseObservations.clear();
        rejectedPoseObservations.clear();
        validPoses.clear();
        rejectedPoses.clear();
        validAprilTagPoses.clear();
        rejectedAprilTagPoses.clear();

        LoopTimingLogger.startTiming("Vision/objDetection");
        if (!ConfigConstants.ROBOT_CONFIG.isDisabled(Subsystem.VISION_OBJECTDETECTION)) {
            objDetectionCamera.io.updateInputs(objDetectionCamera.inputs);
            Logger.processInputs(loggingPrefixObjDetectionCamera, objDetectionCamera.inputs);
            objDetectionCamera.disconnectedAlert.set(!objDetectionCamera.inputs.connected);
            objectPoses.addAll(Arrays.asList(objDetectionCamera.inputs.objectPoses));
            objectTxs.addAll(
                    DoubleStream.of(objDetectionCamera.inputs.objectTxs).boxed().toList());

            fuelTracker.update();
            if (Constants.fullLogging) Logger.recordOutput("Vision/FuelTracker", fuelTracker.getObjectPoses());
        }

        if (!ConfigConstants.ROBOT_CONFIG.isDisabled(Subsystem.VISION_HOPPERDETECTION)) {
            hopperCamera.io.updateInputs(hopperCamera.inputs);
            Logger.processInputs(loggingPrefixHopperCamera, hopperCamera.inputs);
            hopperCamera.disconnectedAlert.set(!hopperCamera.inputs.connected);
            if (hopperCamera.inputs.targetCount != -1) {
                fuelInHopper = hopperCamera.inputs.targetCount;
            }
            if (Constants.fullLogging) Logger.recordOutput("Vision/fuelInHopper", fuelInHopper);
        }

        // fuelTracker.updateDensity();
        // if (fuelTracker.getHighestDensityTranslation().isPresent()) {
        //     Logger.recordOutput(
        //             "Vision/DensestPose",
        //             new Pose2d(fuelTracker.getHighestDensityTranslation().get(), Rotation2d.kZero));
        // }
        LoopTimingLogger.endTiming("Vision/objDetection");

        LoopTimingLogger.startTiming("Vision/aprilTagCameras");

        double latestTimestamp = 0;

        for (int i = 0; i < aprilTagCameras.size(); i++) {
            AprilTagCamera cam = aprilTagCameras.get(i);
            cam.io.updateInputs(cam.inputs);
            Logger.processInputs(loggingPrefixAprilTagCameras[i], cam.inputs);

            cam.disconnectedAlert.set(!cam.inputs.connected);

            validIds.addAll(Arrays.stream(cam.inputs.aprilTagIds).boxed().toList());
            rejectedIds.addAll(
                    Arrays.stream(cam.inputs.invalidAprilTagIds).boxed().toList());

            validPoseObservations.addAll(Arrays.asList(cam.inputs.poseObservations));
            rejectedPoseObservations.addAll(Arrays.asList(cam.inputs.invalidPoseObservations));

            validPoses.addAll(Arrays.asList(cam.inputs.poses));
            rejectedPoses.addAll(Arrays.asList(cam.inputs.invalidPoses));

            validAprilTagPoses.addAll(Arrays.asList(cam.inputs.aprilTagPoses));
            rejectedAprilTagPoses.addAll(Arrays.asList(cam.inputs.invalidAprilTagPoses));

            for (PoseObservation observation : cam.inputs.poseObservations) {
                if (VisionConstants.kAprilTagLayout.getTagPose(observation.id()).isPresent()) {

                    double distanceToTag = VisionConstants.kAprilTagLayout
                            .getTagPose(observation.id())
                            .get()
                            .minus(new Pose3d(RobotState.getGlobalPose()).plus(cam.io.getRobotToCamera()))
                            .getTranslation()
                            .getNorm();

                    if (Constants.fullLogging) {
                        Logger.recordOutput(getName() + "/STDDevX", observation.stdDevX());
                        Logger.recordOutput(getName() + "/STDDevY", observation.stdDevY());
                        Logger.recordOutput(getName() + "/STDDevT", observation.stdDevT());
                    }

                    drive.addVisionMeasurement(new VisionFieldPoseEstimate(
                            observation.robotPose().toPose2d(),
                            observation.timestampSeconds(),
                            VecBuilder.fill(observation.stdDevX(), observation.stdDevY(), observation.stdDevT()),
                            1,
                            distanceToTag));

                    if (latestTimestamp < observation.timestampSeconds()) {
                        latestTimestamp = observation.timestampSeconds();
                        RobotState.updateVisionPose(observation.robotPose().toPose2d(), observation.timestampSeconds());
                    }
                }
            }
        }
        LoopTimingLogger.endTiming("Vision/aprilTagCameras");

        if (Constants.fullLogging)
            Logger.recordOutput("Vision/VisionPose", RobotState.getVisionPose().orElse(Pose2d.kZero));

        Entry<Double, Pose2d> latestFieldToRobot = state.getLatestFieldToRobot();
        if (latestFieldToRobot != null) RobotState.updateGlobalPose(latestFieldToRobot.getValue());
    }

    public void setUseVision(boolean useVision) {
        this.useVision = useVision;
    }

    public List<Pose3d> getDetectedObjects() {
        return objectPoses;
    }

    public boolean isFuelInHopper(int fuelTolerance) {
        return fuelCountDebouncer.calculate(fuelInHopper > fuelTolerance);
    }

    @AutoLogOutput
    public boolean isFuelInHopper() {
        return isFuelInHopper(0);
    }

    public int getFuelInHopper() {
        return fuelInHopper;
    }
}
