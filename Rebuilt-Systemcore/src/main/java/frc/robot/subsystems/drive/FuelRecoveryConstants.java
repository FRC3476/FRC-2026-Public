package frc.robot.subsystems.drive;

/** Starting values for field testing with worn fuel; angles are relative to a level chassis. */
public final class FuelRecoveryConstants {
  private FuelRecoveryConstants() {}

  public static final boolean ENABLED = true;
  public static final double PITCH_OFFSET_RADIANS = 0.0;
  public static final double ROLL_OFFSET_RADIANS = 0.0;
  // Team-confirmed physical mounting: front raised -> positive pitch; left raised -> negative roll.
  public static final double FRONT_UP_PITCH_SIGN = 1.0;
  public static final double LEFT_UP_ROLL_SIGN = -1.0;
  public static final double TRIGGER_TILT_RADIANS = Math.toRadians(2.0);
  public static final double LEVEL_TILT_RADIANS = Math.toRadians(1.25);
  public static final double RECOVERED_LEVEL_SECONDS = 0.10;
  public static final double MIN_PATH_SPEED_MPS = 0.35;
  public static final double REVERSE_SPEED_MPS = 1.50;
  public static final double MAX_REVERSE_TRAVEL_METERS = 1.0;
  public static final double MAX_RECOVERY_SECONDS = 2.5;
  public static final double MAX_SAMPLE_AGE_SECONDS = 0.10;

  // Footprint radius used only to exclude contact with the four actual bumps.
  public static final double ROBOT_RADIUS_METERS =
      0.0254
          * Math.hypot(DriveConstants.kBumperLengthInches, DriveConstants.kBumperWidthInches)
          / 2;
}
