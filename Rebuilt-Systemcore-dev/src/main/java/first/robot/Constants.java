package first.robot;

import org.wpilib.math.util.Units;

public class Constants {
  public static boolean disableHAL = false;

  public static void disableHAL() {
    disableHAL = true;
  }

  public static final double robotWidthWithBumpers = Units.inchesToMeters(34.25);
}
