package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.lib.BLine.Path;
import frc.lib.subsystems.TalonFXMotorType;
import frc.robot.game_util.FieldConstants;
import frc.robot.generated.TunerConstants;

public class DriveConstants {
    public static final boolean useMapleSim = true;
    public static final double kDriveMaxSpeed = 3.65; // TODO: calibrate on Sandspit

    public static final double DRIVE_BASE_RADIUS = Math.max(
            Math.max(
                    Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
                    Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
            Math.max(
                    Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
                    Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

    // Acceleration limits
    // Large numnbers so they don't do anything.
    public static final double MAX_TRANSLATIONAL_ACCEL = 3476.0; // m/s/s
    public static final double MAX_ROTATIONAL_ACCEL = 3476.0; // rad/s/s

    // Dynamic acceleration limit formula weights for: E - elevator.height*b -
    // intakePivot.height*c-(endeffectorpivot.height*a+elevator.height)*d
    public static final double DYNAMIC_ACCEL_WEIGHT_A = 0.0; // Weight for endEffectorPivotPosition
    public static final double DYNAMIC_ACCEL_WEIGHT_B = 0.0; // Weight for elevator height
    public static final double DYNAMIC_ACCEL_WEIGHT_C = 0.0; // Weight for intake pivot height reduction
    public static final double DYNAMIC_ACCEL_WEIGHT_D =
            0.0; // Weight for combined end effector and elevator height reduction

    // Slip Current Characterization Constants (Wall Test)
    public static final double SLIP_START_DELAY = 0.0; // Secs
    public static final double SLIP_RAMP_RATE = 0.5; // Volts/Sec
    public static final double SLIP_MAX_VOLTAGE = 3476.0; // Volts
    public static final double SLIP_VELOCITY_THRESHOLD =
            3476.0; // Velocity derivative indicating wheels started spinning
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

    public static final double kMaxAccelerationMetersPerSecondSquared = 100.0;
    public static final double kMaxXAccelerationMetersPerSecondSquared = 100.0;
    public static final double kMaxYAccelerationMetersPerSecondSquared = 100.0;
    public static final double kDriveMaxAngularRate = 8.2;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = 20.0;
    public static final double kHeadingControllerP = 8.0;
    public static final double kHeadingControllerI = 0;
    public static final double kHeadingControllerD = 0;
    public static final DriveConfiguration kDrivetrain = TunerConstants.createDrivetrain();
    public static final double kRobotWeightPounds = 100;
    public static final double kBumperLengthInches = 34; // TODO: calibrate on Sandspit
    public static final double kBumperWidthInches = 33.75; // TODO: calibrate on Sandspit
    public static final double kWheelCoefficientOfFriction = 1;
    public static final int kDriveMotorCount = 1;
    public static final double kChangeHeadingForBump = 0.5; // Temp
    public static final double kBumpTurnToleranceDeg = 5;
    public static final double kBumpDriverTurnTolerance = 0.8;

    public static final TalonFXMotorType kDriveMotorType = TalonFXMotorType.KRAKEN_X60_FOC;
    public static final TalonFXMotorType kSteerMotorType = TalonFXMotorType.KRAKEN_X44_FOC;

    public static final double kDisabledDriveXStdDev = 1.0;
    public static final double kDisabledDriveYStdDev = 1.0;
    public static final double kDisabledDriveRotStdDev = 1.0;

    public static final double kEnabledDriveXStdDev = 0.3;
    public static final double kEnabledDriveYStdDev = 0.3;
    public static final double kEnabledDriveRotStdDev = 0.2;

    public static final double kDrivePitchThresholdRadians = Units.degreesToRadians(10.0);
    public static final double kDriveRollThresholdRadians = Units.degreesToRadians(10.0);

    public static final double AUTO_ALIGN_PERPENDICULAR_OFFSET = (0.63 + 0.05); // TODO: calibrate on Sandspit
    public static final double AUTO_ALIGN_BARGE_FORWARD_PERPENDICULAR_OFFSET =
            (1.25 - 0.80); // TODO: calibrate on Sandspit
    public static final double AUTO_ALIGN_BARGE_BACKWARD_PERPENDICULAR_OFFSET = (1.1 - 0.175);

    public static final double SCORING_MAX_ROLL_RADIANS = Units.degreesToRadians(5);
    public static final double SCORING_MAX_PITCH_RADIANS = Units.degreesToRadians(5);
    public static final double SCORING_MAX_ROLL_VELOCITY_RADPERSEC = Units.degreesToRadians(10);
    public static final double SCORING_MAX_PITCH_VELOCITY_RADPERSEC = Units.degreesToRadians(10);
    public static final LinearVelocity SCORING_MAX_LINEAR_VELOCITY =
            LinearVelocity.ofRelativeUnits(15.0 / 100, MetersPerSecond);
    public static final AngularVelocity SCORING_MAX_ANGULAR_VELOCITY =
            AngularVelocity.ofRelativeUnits(15.0 / 100, DegreesPerSecond);

    public static final PIDController translationalPID = new PIDController(1.0, 0.0, 0.0);
    public static final PIDController rotationalPID = new PIDController(3.7, 0.0, 0.05); // TODO: calibrate on Sandspit
    public static final PIDController crossTrackPID = new PIDController(2.0, 0.0, 0.0); // TODO: calibrate on Sandspit

    public static final PIDController autoAlignPID = new PIDController(4, 0.0, 0.01); // TODO: calibrate on Sandspit
    public static final PIDController movementDirectionAnglePID = new PIDController(0.5, 0.0, 0.0);

    static {
        autoAlignPID.setTolerance(Units.degreesToRadians(5)); // radiansD
        autoAlignPID.enableContinuousInput(-Math.PI, Math.PI);
    }

    public static final Matrix<N3, N1> RAMP_STD_DEVS = VecBuilder.fill(1, 1, 1);
    public static final double UNSTABLE_WHEELS_THRESHOLD_RADIANS = Units.degreesToRadians(10);
    public static final Matrix<N3, N1> UNSTABLE_STD_DEVS = VecBuilder.fill(0.7, 0.7, 0.7);

    public static final double BUMP_PREDICTION_LOOKAHEAD_SECONDS = 3.0;

    public static final double kSOTMMaxSpeed = 0.2; // TODO: calibrate on Sandspit
    public static final double kSOTMSlewRate = 0.5; // TODO: calibrate on Sandspit

    public static enum ClimbSide {
        LEFT,
        RIGHT,
        NONE
    }

    public static Path neutral_to_alliance = new Path("neutral_to_alliance");
    public static final Pose2d leftPreClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) + Units.inchesToMeters(5),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            + (FieldConstants.towerUprightCenterToCenter / 2.0)
                            + (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            + Units.inchesToMeters(-1.5)),
            new Rotation2d(0));
    public static final Pose2d leftSlamClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) - Units.inchesToMeters(10),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            + (FieldConstants.towerUprightCenterToCenter / 2.0)
                            + (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            - Units.inchesToMeters(2.5)),
            new Rotation2d(0));

    public static final Pose2d leftClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) - Units.inchesToMeters(0.5),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            + (FieldConstants.towerUprightCenterToCenter / 2.0)
                            + (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            - Units.inchesToMeters(2.5)),
            new Rotation2d(0));
    public static final Pose2d rightPreClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) + Units.inchesToMeters(5),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            - (FieldConstants.towerUprightCenterToCenter / 2.0)
                            - (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            - Units.inchesToMeters(-1.5)),
            new Rotation2d(0));
    public static final Pose2d rightSlamClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) - Units.inchesToMeters(10),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            - (FieldConstants.towerUprightCenterToCenter / 2.0)
                            - (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            + Units.inchesToMeters(2.5)),
            new Rotation2d(0));

    public static final Pose2d rightClimbPose = new Pose2d(
            new Translation2d(
                    FieldConstants.towerToAllianceWall + Units.inchesToMeters(3.05) - Units.inchesToMeters(0.5),
                    FieldConstants.fieldCenter.getY()
                            + FieldConstants.towerToFieldCenter
                            - (FieldConstants.towerUprightCenterToCenter / 2.0)
                            - (Units.inchesToMeters(kBumperLengthInches) / 2.0)
                            + Units.inchesToMeters(2.5)),
            new Rotation2d(0));

    public static Path.PathConstraints constraints = new Path.PathConstraints()
            .setMaxVelocityMetersPerSec(3)
            .setMaxAccelerationMetersPerSec2(1.5)
            .setMaxVelocityDegPerSec(100000.0)
            .setMaxAccelerationDegPerSec2(100000.0)
            .setEndTranslationToleranceMeters(0.02)
            .setEndRotationToleranceDeg(1.0);

    // Shooter facing alliance station
    public static final Path RightClimbPath = new Path(
            constraints,
            new Path.Waypoint(rightPreClimbPose, 0.1),
            new Path.RotationTarget(new Rotation2d(0), 0.1),
            new Path.Waypoint(rightSlamClimbPose, Units.inchesToMeters(9.9)),
            new Path.EventTrigger(1.0, "BoxClimb"),
            new Path.Waypoint(rightClimbPose));
    public static final Path LeftClimbPath = new Path(
            constraints,
            new Path.Waypoint(leftPreClimbPose, 0.1),
            new Path.RotationTarget(new Rotation2d(0), 0.1),
            new Path.Waypoint(leftSlamClimbPose, Units.inchesToMeters(9.9)),
            new Path.EventTrigger(1.0, "BoxClimb"),
            new Path.Waypoint(leftClimbPose));
}
