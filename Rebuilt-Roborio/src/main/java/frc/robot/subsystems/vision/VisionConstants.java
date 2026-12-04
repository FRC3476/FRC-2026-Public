package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.RobotBase;
import frc.lib.util.Util.RobotRelativeTransform;
import frc.robot.game_util.FieldConstants;
import java.util.Optional;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.VisionSystemSim;

public class VisionConstants {
    public static final AprilTagFieldLayout kAprilTagLayout =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    public static final Optional<VisionSystemSim> aprilTagSim =
            RobotBase.isSimulation() ? Optional.of(new VisionSystemSim("aprilTagSim")) : Optional.empty();

    public static final Optional<VisionSystemSim> objDetectionSim =
            RobotBase.isSimulation() ? Optional.of(new VisionSystemSim("objDetectionSim")) : Optional.empty();

    public static final double fuelRadiusMeters = FieldConstants.fuelDiameterMeters / 2;

    public static final TargetModel fuelModel = new TargetModel(FieldConstants.fuelDiameterMeters);

    /** A single camera's PhotonVision name and robot-relative transform. */
    public record CameraConfig(String name, RobotRelativeTransform transform) {}

    /**
     * Complete camera layout for one robot.
     * AprilTag cameras are variable-length (different robots may have different counts).
     * ObjDetection cameras use Optional because a robot may not have one.
     */
    public record RobotCameraConfig(
            CameraConfig[] aprilTagCameras,
            Optional<CameraConfig> fieldObjDetectionCamera,
            Optional<CameraConfig> hopperObjDetectionCamera) {}

    private static final RobotCameraConfig SANDSPIT2_CAMERAS = new RobotCameraConfig(
            new CameraConfig[] {
                new CameraConfig(
                        "USB3_REARRIGHT",
                        // camera RearRightCam
                        // Position: X=-0.315819m Y=-0.0508m Z=0.409892m
                        // Rotation: Roll=0° Pitch=-24° Yaw=180°
                        RobotRelativeTransform.builder()
                                .forwardPositive(Meters.of(-0.315819))
                                .leftPositive(Meters.of(-0.0508))
                                .upPositive(Meters.of(0.409892))
                                .rollPositive(Degrees.of(0))
                                .pitchPositive(Degrees.of(-24))
                                .yawPositive(Degrees.of(180))
                                .build()),
                new CameraConfig(
                        "USBC_LEFT",
                        // camera LeftCam
                        // Position: X=-0.139244m Y=0.33088m Z=0.245466m
                        // Rotation: Roll=0° Pitch=0° Yaw=90°
                        RobotRelativeTransform.builder()
                                .forwardPositive(Meters.of(-0.139244))
                                .leftPositive(Meters.of(0.33088))
                                .upPositive(Meters.of(0.245466))
                                .rollPositive(Degrees.of(0))
                                .pitchPositive(Degrees.of(0))
                                .yawPositive(Degrees.of(90))
                                .build()),
                new CameraConfig(
                        "USB3_REARLEFT",
                        // camera RearLeftCam
                        // Position: X=-0.330883m Y=0.0508m Z=0.411325m
                        // Rotation: Roll=0° Pitch=-35° Yaw=180°
                        RobotRelativeTransform.builder()
                                .forwardPositive(Meters.of(-0.330883))
                                .leftPositive(Meters.of(0.0508))
                                .upPositive(Meters.of(0.411325))
                                .rollPositive(Degrees.of(0))
                                .pitchPositive(Degrees.of(-35))
                                .yawPositive(Degrees.of(180))
                                .build()),
                new CameraConfig(
                        "USBC_RIGHT",
                        // camera RightCam
                        // Position: X=-0.139244m Y=-0.33088m Z=0.245466m
                        // Rotation: Roll=0° Pitch=0° Yaw=-90°
                        RobotRelativeTransform.builder()
                                .forwardPositive(Meters.of(-0.139244))
                                .leftPositive(Meters.of(-0.33088))
                                .upPositive(Meters.of(0.245466))
                                .rollPositive(Degrees.of(0))
                                .pitchPositive(Degrees.of(0))
                                .yawPositive(Degrees.of(-90))
                                .build()),
            },
            Optional.of(new CameraConfig(
                    "FRONT",
                    RobotRelativeTransform.builder()
                            .forwardPositive(Meters.of(-0.139244))
                            .leftPositive(Meters.of(-0.33088))
                            .upPositive(Meters.of(0.245466))
                            .rollPositive(Degrees.of(0))
                            .pitchPositive(Degrees.of(0))
                            .yawPositive(Degrees.of(-90))
                            .build())),
            Optional.of(new CameraConfig(
                    "HOPPER",
                    RobotRelativeTransform.builder()
                            .forwardPositive(Meters.of(-0.139244))
                            .leftPositive(Meters.of(-0.33088))
                            .upPositive(Meters.of(0.245466))
                            .rollPositive(Degrees.of(0))
                            .pitchPositive(Degrees.of(0))
                            .yawPositive(Degrees.of(-90))
                            .build())));

    public static final RobotCameraConfig cameras = SANDSPIT2_CAMERAS;

    // April Tags
    public static final int[] kAllowedTagIDs = { // trench tags r bad, got removed
        2, 3, 4, 5, 8, 9, 10, 11, 13, 14, 15, 16, 18, 19, 20, 21, 24, 25, 26, 27, 29, 30, 31, 32
    };

    // Tier 1: Single tag - conservative
    public static final Matrix<N3, N1> singleTagStdDevs = VecBuilder.fill(2, 2, Double.MAX_VALUE);
    // Tier 2: Two-tag multi-tag PnP - moderate confidence, no rotation correction
    public static final Matrix<N3, N1> twoTagStdDevs = VecBuilder.fill(0.5, 0.5, 0.5);
    // Tier 3: 3+ tag multi-tag PnP - high confidence, WITH rotation correction
    public static final Matrix<N3, N1> highConfidenceMultiTagStdDevs = VecBuilder.fill(0.1, 0.1, 0.1);

    public static final Matrix<N3, N1> invalidStdDevs =
            VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    public static final double ambiguityCutoff = 0.05;

    public static final double fuelTrackingLeniencyMeters = 0.2;

    public static final double fuelTrackingMemorySeconds = 5;

    // Per-tier distance exponents
    public static final double singleTagDistanceExponent = 4.0;
    public static final double twoTagDistanceExponent = 3.0;
    public static final double highConfidenceDistanceExponent = 1.5;

    public static final double stdDevsNumTagsExponent = 2;

    // StdDev cap: ensures 3+ tag vision is always more trusted than odometry
    public static final double maxHighConfidenceXYStdDev = 0.15;
    public static final int highConfidenceMinTags = 3;

    public static final double visionPoseThresholdSeconds = 0.1;
    public static final double avgDistanceThresholdMeters = 7;

    public static final int densityRows = 15;
    public static final int densityColumns = 15;
    public static final int neighborRadius = 2;

    public static final boolean densityVisualizationEnabled = false;

    public static final double densityAreaMinX = 5;
    public static final double densityAreaMaxX = 11.5; // TODO: make these values exact

    public static final double objDetectionCameraFOV = 92;

    public static final double fuelSightRangeMeters = 1;

    public static final double fuelMaxTxDegrees = 20;
}
