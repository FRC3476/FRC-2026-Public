package first.robot.subsystems.drive;

import org.wpilib.framework.RobotBase;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.MetersPerSecond;
import first.robot.generated.TunerConstants;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class DriveConstants {
  /** Sim drivetrain physics: maple-sim (chassis mass, yaw inertia, tire friction) instead of CTRE's per-module sim. */
  public static final boolean useMapleSim = true;

  /** Which request the driver's field-relative drive uses. */
  public enum DriveMode {
    /** CTRE's FieldCentric (velocity control, no acceleration limit). */
    CTRE,
    /** OrangeSwerve's StabilityAwareRequest (tip- and traction-limited acceleration). */
    ORANGE_SWERVE
  }

  /** Default drive mode; selectable at runtime on the dashboard as Drive/Mode. */
  public static final DriveMode kDefaultDriveMode = DriveMode.CTRE;
  public static final double kDriveMaxSpeed = 3.65;

  public static final double DRIVE_BASE_RADIUS = Math.max(
      Math.max(
          Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
          Math.hypot(
              TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
      Math.max(
          Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
          Math.hypot(
              TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // Acceleration limits
  // Large numnbers so they don't do anything.
  public static final double MAX_TRANSLATIONAL_ACCEL = 3476.0; // m/s/s
  public static final double MAX_ROTATIONAL_ACCEL = 3476.0; // rad/s/s

  // Dynamic acceleration limit formula weights for: E - elevator.height*b -
  // intakePivot.height*c-(endeffectorpivot.height*a+elevator.height)*d
  public static final double DYNAMIC_ACCEL_WEIGHT_A = 0.0; // Weight for endEffectorPivotPosition
  public static final double DYNAMIC_ACCEL_WEIGHT_B = 0.0; // Weight for elevator height
  public static final double DYNAMIC_ACCEL_WEIGHT_C = 0.0; // Weight for intake pivot height reduction
  public static final double DYNAMIC_ACCEL_WEIGHT_D = 0.0; // Weight for combined end effector and elevator height
                                                           // reduction

  // Slip Current Characterization Constants (Wall Test)
  public static final double SLIP_START_DELAY = 0.0; // Secs
  public static final double SLIP_RAMP_RATE = 0.5; // Volts/Sec
  public static final double SLIP_MAX_VOLTAGE = 3476.0; // Volts
  public static final double SLIP_VELOCITY_THRESHOLD = 3476.0; // Velocity derivative indicating wheels started
                                                               // spinning
  public static final double SLIP_MIN_CURRENT_THRESHOLD = 0.0; // Minimum current threshold

  // Feedforward Characterization Constants
  public static final double FF_START_DELAY = 2.0; // Seconds - allow modules to orient
  public static final double FF_RAMP_RATE = 0.1; // Volts per second

  // Wheel Radius Characterization Constants
  public static final double WHEEL_RADIUS_RAMP_RATE = 0.25; // rad/s per second
  public static final double WHEEL_RADIUS_MAX_VELOCITY = 0.4; // rad/s

  public static final double AUTO_ALIGN_NORM_TOLERANCE = 0.03;

  public static final double DRIVE_TO_POSE_KP = 6.0;
  public static final double DRIVE_TO_POSE_KI = 0.0;
  public static final double DRIVE_TO_POSE_KD = 0.4;

  public static final double DRIVE_TO_CORAL_KP = 6.0;
  public static final double DRIVE_TO_CORAL_KI = 0.0;
  public static final double DRIVE_TO_CORAL_KD = 0.4;
  public static final double DRIVE_TO_CORAL_PERP_OFFSET_METERS = Units.inchesToMeters(-18);

  public static final double ANGLE_KP = 5.0;
  public static final double ANGLE_KD = 0.4;
  public static final double ANGLE_MAX_ACCELERATION = 15.0;

  public static final double kMaxAccelerationMetersPerSecondSquared = 3.0;
  public static final double kMaxXAccelerationMetersPerSecondSquared = 10.0;
  public static final double kMaxYAccelerationMetersPerSecondSquared = 10.0;
  public static final double kDriveMaxAngularRate = 8.2;
  public static final double kMaxAngularSpeedRadiansPerSecondSquared = 20.0;
  public static final double kHeadingControllerP = 8.0;
  public static final double kHeadingControllerI = 0;
  public static final double kHeadingControllerD = 0;
  public static final CommandSwerveDrivetrain kDrivetrain = RobotBase.isSimulation()
      ? SimTunerConstants.createDrivetrain()
      : CompTunerConstants.createDrivetrain();
  public static final double kRobotWeightPounds = 150.0;
  public static final double kBumperLengthInches = 37.5;
  public static final double kBumperWidthInches = 37.75;
  public static final double kWheelCoefficientOfFriction = 1.0;
  public static final int kDriveMotorCount = 1;

  public static final double kDisabledDriveXStdDev = 1.0;
  public static final double kDisabledDriveYStdDev = 1.0;
  public static final double kDisabledDriveRotStdDev = 1.0;

  public static final double kEnabledDriveXStdDev = 0.3;
  public static final double kEnabledDriveYStdDev = 0.3;
  public static final double kEnabledDriveRotStdDev = 0.2;

  public static final double kDrivePitchThresholdRadians = Units.degreesToRadians(10.0);
  public static final double kDriveRollThresholdRadians = Units.degreesToRadians(10.0);

  public static final double AUTO_ALIGN_PERPENDICULAR_OFFSET = 0.63 + 0.05;
  public static final double AUTO_ALIGN_BARGE_FORWARD_PERPENDICULAR_OFFSET = 1.25 - .80;
  public static final double AUTO_ALIGN_BARGE_BACKWARD_PERPENDICULAR_OFFSET = 1.1 - .175;

  public static final double SCORING_MAX_ROLL_RADIANS = Units.degreesToRadians(5);
  public static final double SCORING_MAX_PITCH_RADIANS = Units.degreesToRadians(5);
  public static final double SCORING_MAX_ROLL_VELOCITY_RADPERSEC = Units.degreesToRadians(10);
  public static final double SCORING_MAX_PITCH_VELOCITY_RADPERSEC = Units.degreesToRadians(10);
  public static final LinearVelocity SCORING_MAX_LINEAR_VELOCITY = MetersPerSecond.of(15.0 / 100);
  public static final AngularVelocity SCORING_MAX_ANGULAR_VELOCITY = DegreesPerSecond.of(7.0);
}
