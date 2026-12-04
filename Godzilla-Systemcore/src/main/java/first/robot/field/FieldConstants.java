package first.robot.field;

import first.robot.subsystems.vision.VisionConstants;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;

public class FieldConstants {
  /** AdvantageKit-safe loggable version of `AprilTag` that contains data we want without lookups */
  public static record AprilTagStruct(int fiducialId, Pose3d pose) {
  }

  /** Distance from the center of the April Tag on the Face to the center of the Pole */
  public static final double tagToReef = Units.inchesToMeters(6.469);

  public static final double distanceToTag = Units.inchesToMeters(10);

  public static final double fieldLength = Units.inchesToMeters(690.876);
  public static final double fieldWidth = Units.inchesToMeters(317);
  public static final double startingLineX = Units.inchesToMeters(299.438);

  /** Used for calculating HPS zoning */
  public static final double halfFieldWidth = fieldWidth / 2;

  public static final double halfFieldLength = fieldLength / 2;

  /*
   * April Tag Lookup
   */
  public static final AprilTagStruct blueHPSDriverRight = new AprilTagStruct(12, VisionConstants.fieldLayout.getTagPose(
      12).get());
  public static final AprilTagStruct blueHPSDriverLeft = new AprilTagStruct(13, VisionConstants.fieldLayout.getTagPose(
      13).get());

  public static final Integer blueProcessor = 16;
  public static final AprilTagStruct blueBarge = new AprilTagStruct(14, VisionConstants.fieldLayout.getTagPose(14)
      .get());

  // See Allred's sheet for why they're AB/CD/EF/etc
  public static final ReefFace blueReefAB = new ReefFace(new AprilTagStruct(18, VisionConstants.fieldLayout.getTagPose(
      18).get()));
  public static final ReefFace blueReefCD = new ReefFace(new AprilTagStruct(17, VisionConstants.fieldLayout.getTagPose(
      17).get()));
  public static final ReefFace blueReefEF = new ReefFace(new AprilTagStruct(22, VisionConstants.fieldLayout.getTagPose(
      22).get()));
  public static final ReefFace blueReefGH = new ReefFace(new AprilTagStruct(21, VisionConstants.fieldLayout.getTagPose(
      21).get()));
  public static final ReefFace blueReefIJ = new ReefFace(new AprilTagStruct(20, VisionConstants.fieldLayout.getTagPose(
      20).get()));
  public static final ReefFace blueReefKL = new ReefFace(new AprilTagStruct(19, VisionConstants.fieldLayout.getTagPose(
      19).get()));

  public static final AprilTagStruct redHPSDriverLeft = new AprilTagStruct(1, VisionConstants.fieldLayout.getTagPose(1)
      .get());
  public static final AprilTagStruct redHPSDriverRight = new AprilTagStruct(2, VisionConstants.fieldLayout.getTagPose(2)
      .get());

  public static final Integer redProcessor = 3;
  public static final AprilTagStruct redBarge = new AprilTagStruct(4, VisionConstants.fieldLayout.getTagPose(4).get());

  public static final ReefFace redReefAB = new ReefFace(new AprilTagStruct(7, VisionConstants.fieldLayout.getTagPose(7)
      .get()));
  public static final ReefFace redReefCD = new ReefFace(new AprilTagStruct(8, VisionConstants.fieldLayout.getTagPose(8)
      .get()));
  public static final ReefFace redReefEF = new ReefFace(new AprilTagStruct(9, VisionConstants.fieldLayout.getTagPose(9)
      .get()));
  public static final ReefFace redReefGH = new ReefFace(new AprilTagStruct(10, VisionConstants.fieldLayout.getTagPose(
      10).get()));
  public static final ReefFace redReefIJ = new ReefFace(new AprilTagStruct(11, VisionConstants.fieldLayout.getTagPose(
      11).get()));
  public static final ReefFace redReefKL = new ReefFace(new AprilTagStruct(6, VisionConstants.fieldLayout.getTagPose(6)
      .get()));

  public static final List<ReefFace> blueReefTags = List.of(blueReefAB, blueReefCD, blueReefEF, blueReefGH, blueReefIJ,
      blueReefKL);
  public static final List<ReefFace> redReefTags = List.of(redReefAB, redReefCD, redReefEF, redReefGH, redReefIJ,
      redReefKL);

  public static final List<AprilTagStruct> blueHPSTags = List.of(blueHPSDriverLeft, blueHPSDriverRight);
  public static final List<AprilTagStruct> redHPSTags = List.of(redHPSDriverLeft, redHPSDriverRight);

  /**
   * Map of alignment offsets for each reef face. These offsets can be adjusted via StreamDeck buttons to fine-tune
   * robot positioning for each reef face.
   */
  private static final Map<ReefFace, Transform2d> reefFaceOffsets = new HashMap<>();

  static {
    // Blue alliance reef faces
    reefFaceOffsets.put(blueReefAB, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(blueReefCD, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(blueReefEF, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(blueReefGH, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(blueReefIJ, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(blueReefKL, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));

    // Red alliance reef faces
    reefFaceOffsets.put(redReefAB, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(redReefCD, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(redReefEF, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(redReefGH, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(redReefIJ, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
    reefFaceOffsets.put(redReefKL, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
  }

  /**
   * Gets the alignment offset for a specific reef face.
   *
   * @param reefFace The reef face to get the offset for
   * @return The Transform2d offset for the specified reef face, or a zero offset if not found
   */
  public static Transform2d getReefFaceOffset(ReefFace reefFace) {
    return reefFaceOffsets.getOrDefault(
        reefFace, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
  }

  /**
   * Sets the alignment offset for a specific reef face.
   *
   * @param reefFace The reef face to set the offset for
   * @param offset The Transform2d offset to apply
   */
  public static void setReefFaceOffset(ReefFace reefFace, Transform2d offset) {
    reefFaceOffsets.put(reefFace, offset);
  }

  /**
   * Resets the alignment offset for a specific reef face to zero.
   *
   * @param reefFace The reef face to reset
   */
  public static void resetReefFaceOffset(ReefFace reefFace) {
    reefFaceOffsets.put(reefFace, new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO));
  }

  /** Resets all reef face offsets to zero. */
  public static void resetAllReefFaceOffsets() {
    Transform2d defaultOffset = new Transform2d(new Translation2d(0, 0), Rotation2d.ZERO);
    for (ReefFace reefFace : reefFaceOffsets.keySet()) {
      reefFaceOffsets.put(reefFace, defaultOffset);
    }
  }
}
