package first.robot.subsystems.vision;

import java.util.Arrays;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

public class VisionConstants {
  public static final String DETECTION_LIMELIGHT = "limelight-intake";
  public static final Field fieldLayout = Field.loadField(
      Fields.FRC_2025_REEFSCAPE_WELDED);
  public static final Field kAprilTagLayout = Field.loadField(
      Fields.FRC_2025_REEFSCAPE_WELDED);

  // Camera A (left side)
  public static final double kCameraAPitchDegrees = 11.57;
  public static final double kCameraAPitchRads = Units.degreesToRadians(kCameraAPitchDegrees);
  public static final double kCameraAHeightOffGroundMeters = Units.inchesToMeters(8.580998);
  public static final String kLimelightATableName = "limelight-left";
  public static final double kRobotToCameraAForward = Units.inchesToMeters(-11.422523);
  public static final double kRobotToCameraASide = Units.inchesToMeters(-10.365637);
  public static final Rotation2d kCameraAYawOffset = Rotation2d.fromDegrees(-148.64);
  public static final double kCameraARollDegrees = -9.97;
  public static final Transform2d kRobotToCameraA = new Transform2d(
      new Translation2d(kRobotToCameraAForward, kRobotToCameraASide), kCameraAYawOffset);

  // Camera B (right side)
  public static final double kCameraBPitchDegrees = 11.57;
  public static final double kCameraBPitchRads = Units.degreesToRadians(kCameraBPitchDegrees);
  public static final double kCameraBHeightOffGroundMeters = Units.inchesToMeters(8.580998);
  public static final String kLimelightBTableName = "limelight-right";
  public static final double kRobotToCameraBForward = Units.inchesToMeters(-11.422523);
  public static final double kRobotToCameraBSide = Units.inchesToMeters(10.365637);
  public static final Rotation2d kCameraBYawOffset = Rotation2d.fromDegrees(148.64);
  public static final double kCameraBRollDegrees = 9.97;
  public static final Transform2d kRobotToCameraB = new Transform2d(
      new Translation2d(kRobotToCameraBForward, kRobotToCameraBSide), kCameraBYawOffset);

  // April Tags

  public static final int[] kAllowedTagIDs = {17, 18, 19, 20, 21, 22, 6, 7, 8, 9, 10, 11};

  public static final Field kAprilTagLayoutReefsOnly = new Field(kAprilTagLayout.name, kAprilTagLayout.season,
      kAprilTagLayout.game, kAprilTagLayout.fieldImage, kAprilTagLayout.getFieldLength(), kAprilTagLayout
          .getFieldWidth(),
      kAprilTagLayout.program, kAprilTagLayout.getTags().stream()
          .filter(tag -> Arrays.stream(kAllowedTagIDs).anyMatch(element -> element == tag.getID())).toList());

  // Vision processing constants
  public static final double kDefaultAmbiguityThreshold = 0.19;
  public static final double kDefaultYawDiffThreshold = 5.0;
  public static final double kTagAreaThresholdForYawCheck = 2.0;
  public static final double kTagMinAreaForSingleTagMegatag = 1.0;
  public static final double kTagMinAreaForMultipleTagMegatag = 0.4;
  public static final double kDefaultZThreshold = 0.5;
  public static final double kDefaultNormThreshold = 1.0;
  public static final double kMinAmbiguityToFlip = 0.08;
  public static final double kXStdDevCoefficent = 0.3;
  public static final double kYStdDevCoefficent = 0.3;

  public static final double thetaStdDevCoefficient = 3476.0;

  public static final double kCameraHorizontalFOVDegrees = 81.0;
  public static final double kCameraVerticalFOVDegrees = 55.0;
  public static final int kCameraImageWidth = 1280;
  public static final int kCameraImageHeight = 800;
  public static final double kScoringConfidenceThreshold = 0.7;
  // NetworkTables constants
  public static final String kBoundingBoxTableName = "BoundingBoxes";

  // Large variance used to downweight unreliable vision measurements
  public static final double kLargeVariance = 1e6;
  // Standard deviation constants
  public static final int kMegatag1XStdDevIndex = 0;
  public static final int kMegatag1YStdDevIndex = 1;
  public static final int kMegatag1YawStdDevIndex = 5;
  // Standard deviation array indices for Megatag2
  public static final int kMegatag2XStdDevIndex = 6;
  public static final int kMegatag2YStdDevIndex = 7;
  public static final int kMegatag2YawStdDevIndex = 11;
  // Validation constants
  public static final int kMinFiducialCount = 1;
  public static final int kExpectedStdDevArrayLength = 12;

  // Coral Position Constants
  public static final double kIntakeCameraHeight = Units.inchesToMeters(36.916501);
  public static final double kIntakeCameraPitchDegrees = 62.5;
  public static final double kIntakeCameraOffset = Units.inchesToMeters(-1.852118);
  public static final double kIntakeCameraHorizontalFOVDegrees = 62.5;
  public static final double kIntakeCameraVerticalFOVDegrees = 48.9;
  public static final double coralObservationDistanceThreshold = 0.15;
  public static final double coralObservationTimeThreshold = 1.5;
  public static final int coralObservationMinObservations = 3;
}
