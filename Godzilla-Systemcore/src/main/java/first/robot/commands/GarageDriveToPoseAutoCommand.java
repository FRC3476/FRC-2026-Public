package first.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotVelocity;
import first.robot.Constants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.drive.DriveSubsystem;
import first.robot.subsystems.led.Led;
import first.robot.subsystems.led.Led.DEFAULT_LED_STATE;
import first.robot.subsystems.superstructure.SuperstructureState;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;

public class GarageDriveToPoseAutoCommand extends Command {
  private final ProfiledPIDController distanceController = new ProfiledPIDController(
      DriveConstants.DRIVE_TO_POSE_KP,
      DriveConstants.DRIVE_TO_POSE_KI,
      DriveConstants.DRIVE_TO_POSE_KD,
      new TrapezoidProfile.Constraints(
          (DriveConstants.kDriveMaxSpeed),
          DriveConstants.kMaxAccelerationMetersPerSecondSquared));
  private final ProfiledPIDController angleController = new ProfiledPIDController(
      DriveConstants.ANGLE_KP,
      0.0,
      DriveConstants.ANGLE_KD,
      new TrapezoidProfile.Constraints(
          DriveConstants.kDriveMaxAngularRate, DriveConstants.ANGLE_MAX_ACCELERATION));

  private final DriveSubsystem drive;
  private final Led led;
  private final Supplier<Pose2d> targetPoseSupplier;

  private double ffMinRadius = 0.0, ffMaxRadius = 0.1;

  private double maxVelocity = DriveConstants.kDriveMaxSpeed;

  private final ApplyRobotVelocity robotSpeeds = new ApplyRobotVelocity()
      .withDriveRequestType(DriveRequestType.Velocity)
      .withDesaturateWheelVelocities(true);

  public Command ledRainbow;

  public GarageDriveToPoseAutoCommand(
      RobotContainer container, Supplier<Pose2d> targetPoseSupplier) {
    drive = container.getDrive();
    addRequirements(drive);
    led = container.getLed();
    this.targetPoseSupplier = targetPoseSupplier;
    distanceController.setTolerance(Units.inchesToMeters(0.7));
    angleController.setTolerance(Units.degreesToRadians(1.5));
  }

  public Trigger atSetpoint() {
    return new Trigger(() -> distanceController.atSetpoint() && angleController.atSetpoint());
  }

  public GarageDriveToPoseAutoCommand withJoystickRumble(Command rumbleCommand) {
    atSetpoint().onTrue(Commands.deferredProxy(() -> rumbleCommand));

    return this;
  }

  @Override
  public void initialize() {
    RobotState.setReadyToScore(false);
  }

  // Heavily inspired by 6328's `AutoAlignController` from 2024
  // https://github.com/Mechanical-Advantage/RobotCode2024/blob/main/src/main/java/org/littletonrobotics/frc2024/subsystems/drive/controllers/AutoAlignController.java#L135
  @Override
  public void execute() {

    Pose2d robotPoseOriginal = RobotState.getGlobalPose();
    Logger.recordOutput("Align Offset Inches", Constants.kAlignOffset);
    Logger.recordOutput("Align OffsetFB Inches", Constants.kAlignOffsetFB);
    Pose2d robot = robotPoseOriginal.plus(
        new Transform2d(
            Units.inchesToMeters(Constants.kAlignOffsetFB),
            Units.inchesToMeters(Constants.kAlignOffset),
            Rotation2d.ZERO));
    Pose2d target = targetPoseSupplier.get();

    if (RobotState.getSuperstructureTargetState().isL4State()) {
      maxVelocity = DriveConstants.kDriveMaxSpeed / 5;
    } else {
      maxVelocity = DriveConstants.kDriveMaxSpeed;
    }

    double currentDistance = robot.getTranslation().getDistance(target.getTranslation());
    double ffScaler = Math.clamp((currentDistance - ffMinRadius) / (ffMaxRadius - ffMinRadius), 0.0, 1.0);

    Translation2d translationalError = robot.getTranslation().minus(target.getTranslation());
    Rotation2d angularError = robot.getRotation().minus(target.getRotation());

    // Magnitude of translational velocity, meaning that x & y are controlled together
    double translationalSpeed = distanceController.getSetpoint().velocity * ffScaler
        + Math.clamp(
            distanceController.calculate(translationalError.getNorm(), 0),
            -maxVelocity,
            maxVelocity);
    translationalSpeed = !distanceController.atGoal() ? translationalSpeed : 0;

    double anglularVelocity = angleController.getSetpoint().velocity * ffScaler
        + angleController.calculate(angularError.getRadians(), 0);
    anglularVelocity = !angleController.atGoal() ? anglularVelocity : 0;

    Translation2d velocity = new Translation2d(translationalSpeed, translationalError.getAngle().orElse(
        Rotation2d.ZERO));

    ChassisVelocities speeds = new ChassisVelocities(velocity.getX(), velocity.getY(), anglularVelocity)
        .toRobotRelative(robot.getRotation());

    drive.setControl(robotSpeeds.withVelocity(speeds));

    Logger.recordOutput("Commands/" + getName() + "/Robot", robot);
    Logger.recordOutput("Commands/" + getName() + "/Target", target);
    Logger.recordOutput("Commands/" + getName() + "/Error/Translational", translationalError);
    Logger.recordOutput("Commands/" + getName() + "/Error/Angular", angularError);
    Logger.recordOutput(
        "Commands/" + getName() + "/AtGoal/Translation", distanceController.atGoal());
    Logger.recordOutput("Commands/" + getName() + "/AtGoal/Angle", angleController.atGoal());
    Logger.recordOutput("Commands/" + getName() + "/Speeds/Translational", translationalSpeed);
    Logger.recordOutput("Commands/" + getName() + "/Speeds/ChassisVelocities", speeds);

    // turn on LEDs when at the right position and in a coral scoring state
    // if in L4_AIM, do that only if the robot is stable
    if (distanceController.atSetpoint()
        && angleController.atSetpoint()
        && RobotState.getSuperstructureState() == RobotState.getSuperstructureTargetState()
        && RobotState.getSuperstructureState().isCoralScoringState()
        && (RobotState.getSuperstructureState() != SuperstructureState.L4_AIM
            || drive.isRobotStable())) {
      led.setLedState(DEFAULT_LED_STATE.GARAGE_DRIVE_ALIGNED);
    }

    if (RobotState.getSuperstructureState().isCoralScoringState()
        && RobotState.getSuperstructureState() == RobotState.getSuperstructureTargetState()
        && (RobotState.getSuperstructureState() != SuperstructureState.L4_AIM
            || (drive.isRobotStable()
                && distanceController.atSetpoint()
                && angleController.atSetpoint()))) {
      RobotState.setReadyToScore(true);
    }
  }

  @Override
  public void end(boolean interrupt) {
    drive.setControl(robotSpeeds.withVelocity(new ChassisVelocities()));
    distanceController.reset(0);
    angleController.reset(0);
    led.setLedState(DEFAULT_LED_STATE.NONE);
    RobotState.setReadyToScore(false);
  }

  @Override
  public boolean isFinished() {
    return RobotState.getSuperstructureState().isCoralScoringState()
        && RobotState.getSuperstructureState() == RobotState.getSuperstructureTargetState()
        && (RobotState.getSuperstructureState() != SuperstructureState.L4_AIM
            || (drive.isRobotStable()
                && distanceController.atSetpoint()
                && angleController.atSetpoint()));
  }

  // public Trigger canShoot(
  // double distanceTolerance, double rotationTolerance, double velocityTolerance) {
  // return new Trigger(
  // () ->
  // Math.abs(distanceController.getPositionError()) < distanceTolerance
  // && Math.abs(angleController.getPositionError()) < rotationTolerance
  // && Math.hypot(
  // drive.getChassisVelocities().vx,
  // drive.getChassisVelocities().vy)
  // < velocityTolerance);
  // }
}
