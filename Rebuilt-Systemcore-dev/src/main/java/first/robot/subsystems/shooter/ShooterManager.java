package first.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;

import first.lib.subsystems.StateMachine;
import first.lib.util.MathHelpers;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.shooter.ShooterConstants.ShooterOverride;
import first.robot.subsystems.shooter.ShooterConstants.ShooterState;

public class ShooterManager extends StateMachine<ShooterState> {

  private Hood hood;
  private Shooter shooter;
  private RobotState robotState;
  private ShooterOverride override = ShooterOverride.NONE;

  public static final ShootingValues TRENCH_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(3.470);
  public static final ShootingValues CORNER_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(5.181);
  public static final ShootingValues HUB_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(1.443);
  public static final ShootingValues TOWER_SHOOTING_VALUES = ShootingValues.calculateBasedonDistance(3.612);
  public static final ShootingValues PIT_SHOOTING_VALUES = new ShootingValues(Units
      .rotationsPerMinuteToRadiansPerSecond(1100), 0.97);
  public static final ShootingValues ZERO = new ShootingValues(0, HoodConstants.STOWED_ANGLE_RADIANS, false);
  public static final ShootingValues PRE_SPIN = new ShootingValues(ShooterConstants.PRE_SHIFT_SPINUP_RadPS,
      HoodConstants.STOWED_ANGLE_RADIANS, false);

  private Translation2d shooterPose = Translation2d.ZERO;
  private Translation2d shooterVelocity = Translation2d.ZERO;
  private Translation2d[] shooterState = new Translation2d[2];
  private ShootingValues cachedOTMValues = new ShootingValues(0, 0, false);
  private ShootingValues cachedPassingValue = new ShootingValues(0, 0, false);

  public ShooterManager(RobotContainer container, RobotState robotState) {
    this(container.getShooter(), container.getHood(), robotState);
  }

  ShooterManager(Shooter shooter, Hood hood, RobotState robotState) {
    super("ShooterManager", ShooterState.IDLE, shooter, hood);
    this.hood = hood;
    this.shooter = shooter;
    this.robotState = robotState;
  }

  @Override
  public void updateState() {}

  @Override
  public void periodic() {
    super.periodic();
    Logger.recordOutput("ShooterManager/canShoot", getShootingValues().getCanShoot());

    // Read gyro/odometry-fused field-relative speeds (wheel-odom vx/vy, Pigeon2
    // yaw rate). Using measured (not PID-commanded) omega breaks the positive
    // feedback loop: commanded ω → ω×r tip velocity → virtual-hub tangential
    // offset → desired-heading setpoint shift → wrapped PID error → sign-flipped
    // commanded ω. Robot inertia low-pass-filters measured ω, so the virtual hub
    // can't snap faster than the chassis can physically rotate.
    ChassisVelocities sotmSpeeds = robotState.getLatestFusedFieldRelativeChassisSpeed();

    // Project pose forward by phase delay to compensate for sensor/computation latency
    ChassisVelocities robotRelSpeeds = sotmSpeeds.toRobotRelative(RobotState.getGlobalPose().getRotation());
    Pose2d projectedPose = RobotState.getGlobalPose()
        .plus(new Twist2d(robotRelSpeeds.vx * ShooterConstants.SOTM_PHASE_DELAY_SECONDS,
            robotRelSpeeds.vy * ShooterConstants.SOTM_PHASE_DELAY_SECONDS,
            robotRelSpeeds.omega * ShooterConstants.SOTM_PHASE_DELAY_SECONDS).exp());
    shooterPose = projectedPose.getTranslation()
        .plus(ShooterConstants.ROBOT_TO_SHOOTER_METERS.rotateBy(projectedPose.getRotation()));
    // Shooter velocity with cross product using measured omega.
    // Using gyro-measured omega (not PID-commanded) breaks the feedback loop:
    // robot inertia acts as a natural low-pass filter on actual rotation rate.
    shooterVelocity = new Translation2d(sotmSpeeds.vx, sotmSpeeds.vy)
        .plus(MathHelpers.crossProductWithRotation(ShooterConstants.ROBOT_TO_SHOOTER_METERS, sotmSpeeds.omega)
            .rotateBy(projectedPose.getRotation()));
    shooterState[0] = shooterPose;
    shooterState[1] = shooterPose.plus(shooterVelocity);
    Logger.recordOutput("ShooterManager/shooterPose", shooterPose);
    Logger.recordOutput("ShooterManager/shooterVelocity", shooterVelocity);
    Logger.recordOutput("ShooterManager/shooterState", shooterState);

    // Keep virtual hub always up-to-date so SOTM hub rotation targets the real hub
    // even before startShooting() runs. When velocity is zero, virtual hub == actual hub.
    cachedOTMValues = ShootingValues.calculateOTMShootingParameters(shooterPose, shooterVelocity);
    cachedPassingValue = ShootingValues.calculatePassingValues(shooterPose, RobotState.getPassingTarget());
  }

  private ShootingValues getShootingValues() {
    return switch (getState()) {
      case IDLE -> RobotState.preSpinAllowed() ? PRE_SPIN : ZERO;
      case PASSING -> override == ShooterOverride.PIT ? PIT_SHOOTING_VALUES : cachedPassingValue;
      case FIRING -> switch (override) {
        case NONE -> cachedOTMValues;
        case HUB -> HUB_SHOOTING_VALUES;
        case TOWER -> TOWER_SHOOTING_VALUES;
        case CORNER -> CORNER_SHOOTING_VALUES;
        case TRENCH -> TRENCH_SHOOTING_VALUES;
        case PIT -> PIT_SHOOTING_VALUES;
        case TUNING -> ZERO;
      };
    };
  }

  @AutoLogOutput(key = "ShooterManager/FlywheelRadiansPerSecond")
  double getShooterTarget() {
    return getShootingValues().getFlywheelRadPS();
  }

  @AutoLogOutput(key = "ShooterManager/HoodRadians")
  double getHoodTarget() {
    return getShootingValues().getHoodRad();
  }

  public Command startShooting() {
    return setStateCommand(ShooterState.FIRING);
  }

  public Command startPassing() {
    return setStateCommand(ShooterState.PASSING);
  }

  public Command stopShooting() {
    return setStateCommand(ShooterState.IDLE);
  }

  public Command endShootingCycle() {
    if (RobotBase.isReal()) {
      return hood.zeroHoodCommand();
    }
    return Commands.none();
  }

  public void setShooterOverride(ShooterOverride override) {
    this.override = override;
  }

  @AutoLogOutput
  public ShooterOverride getShooterOverride() {
    return override;
  }

  @AutoLogOutput
  public boolean isShooting() {
    return getState() == ShooterState.FIRING;
  }

  @AutoLogOutput
  public boolean isPassing() {
    return getState() == ShooterState.PASSING;
  }

  public boolean isAtSetpoint() {
    return hood.isAtSetpoint() && shooter.isAtSetpoint();
  }
}
