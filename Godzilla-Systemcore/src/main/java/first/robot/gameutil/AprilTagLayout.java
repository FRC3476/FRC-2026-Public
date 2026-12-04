package first.robot.gameutil;

import java.util.Arrays;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

public class AprilTagLayout {
  // April Tag Layout
  public static final Field kAprilTagLayout = Field.loadField(
      Fields.FRC_2025_REEFSCAPE_WELDED);
  public static final int[] kAllowedTagIDs = {17, 18, 19, 20, 21, 22, 6, 7, 8, 9, 10, 11};
  public static final Field kAprilTagLayoutReefsOnly = new Field(kAprilTagLayout.name, kAprilTagLayout.season,
      kAprilTagLayout.game, kAprilTagLayout.fieldImage, kAprilTagLayout.getFieldLength(), kAprilTagLayout
          .getFieldWidth(),
      kAprilTagLayout.program, kAprilTagLayout.getTags().stream()
          .filter(tag -> Arrays.stream(kAllowedTagIDs).anyMatch(element -> element == tag.getID())).toList());

  public static final double kFieldWidthMeters = kAprilTagLayout.getFieldWidth();
  public static final double kFieldLengthMeters = kAprilTagLayout.getFieldLength();
}
