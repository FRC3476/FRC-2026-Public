package first.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotVelocity;
import first.lib.util.MathHelpers;
import first.lib.util.Util;
import first.robot.Constants;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.RobotState;
import first.robot.subsystems.drive.DriveSubsystem;
import java.util.function.DoubleSupplier;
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

public class ParallelDriveCommand extends Command {
  private final ProfiledPIDController perpendicularController = new ProfiledPIDController(
      DriveConstants.DRIVE_TO_POSE_KP,
      DriveConstants.DRIVE_TO_POSE_KI,
      DriveConstants.DRIVE_TO_POSE_KD,
      new TrapezoidProfile.Constraints(
          (DriveConstants.kDriveMaxSpeed / 3),
          DriveConstants.kMaxAccelerationMetersPerSecondSquared / 3));
  private final ProfiledPIDController angleController = new ProfiledPIDController(
      DriveConstants.ANGLE_KP,
      0.0,
      DriveConstants.ANGLE_KD,
      new TrapezoidProfile.Constraints(
          DriveConstants.kDriveMaxAngularRate, DriveConstants.ANGLE_MAX_ACCELERATION / 3));

  private final DriveSubsystem drive;
  private final Supplier<Pose2d> targetPoseSupplier;
  private final DoubleSupplier parallelSpeedSupplier;

  private double ffMinRadius = 0.0, ffMaxRadius = 0.1;

  private final ApplyRobotVelocity robotSpeeds = new ApplyRobotVelocity()
      .withDriveRequestType(DriveRequestType.Velocity)
      .withDesaturateWheelVelocities(true);

  public ParallelDriveCommand(
      DriveSubsystem drive,
      Supplier<Pose2d> targetPoseSupplier,
      DoubleSupplier parallelSpeedSupplier) {
    addRequirements(drive);

    this.drive = drive;
    this.targetPoseSupplier = targetPoseSupplier;
    this.parallelSpeedSupplier = parallelSpeedSupplier;
    perpendicularController.setTolerance(Units.inchesToMeters(0.5));
    angleController.setTolerance(Units.degreesToRadians(0.5));
  }

  public ParallelDriveCommand withJoystickRumble(Command rumbleCommand) {
    atSetpoint().onTrue(Commands.deferredProxy(() -> rumbleCommand));

    return this;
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

    Translation2d targetToRobot = robot.getTranslation().minus(target.getTranslation());
    Translation2d targetRoationUnitVector = new Translation2d(
        target.getRotation().rotateBy(Rotation2d.CW_90DEG).getSin(),
        target.getRotation().rotateBy(Rotation2d.CW_90DEG).getCos());
    double distanceToTargetInRotationDirection = -MathHelpers.dotProduct(targetToRobot, targetRoationUnitVector);

    double currentDistance = distanceToTargetInRotationDirection;
    double ffScaler = Math.clamp((currentDistance - ffMinRadius) / (ffMaxRadius - ffMinRadius), 0.0, 1.0);

    double perpendicularError = distanceToTargetInRotationDirection;
    Rotation2d angularError = robot.getRotation().minus(target.getRotation());

    // Magnitude of translational velocity, meaning that x & y are controlled together
    double perpendicularSpeed = perpendicularController.getSetpoint().velocity * ffScaler
        + Math.clamp(
            perpendicularController.calculate(perpendicularError, 0),
            -DriveConstants.kDriveMaxSpeed / 3,
            DriveConstants.kDriveMaxSpeed / 3);
    perpendicularSpeed = !perpendicularController.atGoal() ? perpendicularSpeed : 0;

    double anglularVelocity = angleController.getSetpoint().velocity * ffScaler
        + angleController.calculate(angularError.getRadians(), 0);
    anglularVelocity = !angleController.atGoal() ? anglularVelocity : 0;

    double xJoy = parallelSpeedSupplier.getAsDouble();
    xJoy = Util.handleDeadband(xJoy, 0.05);
    xJoy = Math.copySign(xJoy * xJoy, xJoy);

    Translation2d velocity = new Translation2d(perpendicularSpeed, xJoy * DriveConstants.kDriveMaxSpeed);
    velocity = velocity.rotateBy(target.getRotation());

    ChassisVelocities speeds = new ChassisVelocities(velocity.getX(), velocity.getY(), anglularVelocity)
        .toRobotRelative(robot.getRotation());

    drive.setControl(robotSpeeds.withVelocity(speeds));

    Logger.recordOutput("Commands/" + getName() + "/Robot", robot);
    Logger.recordOutput("Commands/" + getName() + "/Target", target);
    Logger.recordOutput("Commands/" + getName() + "/Error/Perpendicular", perpendicularError);
    Logger.recordOutput("Commands/" + getName() + "/Error/Angular", angularError);
    Logger.recordOutput(
        "Commands/" + getName() + "/AtGoal/Perpendicular", perpendicularController.atGoal());
    Logger.recordOutput("Commands/" + getName() + "/AtGoal/Angle", angleController.atGoal());
    Logger.recordOutput("Commands/" + getName() + "/Speeds/Perpendicular", perpendicularSpeed);
    Logger.recordOutput(
        "Commands/" + getName() + "/Speeds/Parallel", parallelSpeedSupplier.getAsDouble());
    Logger.recordOutput("Commands/" + getName() + "/Speeds/ChassisVelocities", speeds);
  }

  @Override
  public void end(boolean interrupt) {
    drive.setControl(robotSpeeds.withVelocity(new ChassisVelocities()));
    perpendicularController.reset(0);
    angleController.reset(0);
  }

  public Trigger atSetpoint() {
    return new Trigger(() -> perpendicularController.atSetpoint() && angleController.atSetpoint());
  }
}
