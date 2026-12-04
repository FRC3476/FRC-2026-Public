package first.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.field.FieldUtils;
import first.robot.RobotState;
import first.robot.subsystems.drive.DriveSubsystem;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.Trigger;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;

public class DriveToPosePIDCommand extends Command {
  private final PIDController xController = new PIDController(
      DriveConstants.DRIVE_TO_POSE_KP,
      DriveConstants.DRIVE_TO_POSE_KI,
      DriveConstants.DRIVE_TO_POSE_KD);
  private final PIDController yController = new PIDController(
      DriveConstants.DRIVE_TO_POSE_KP,
      DriveConstants.DRIVE_TO_POSE_KI,
      DriveConstants.DRIVE_TO_POSE_KD);
  private final ProfiledPIDController angleController = new ProfiledPIDController(
      DriveConstants.ANGLE_KP,
      0.0,
      DriveConstants.ANGLE_KD,
      new TrapezoidProfile.Constraints(
          DriveConstants.kDriveMaxAngularRate, DriveConstants.ANGLE_MAX_ACCELERATION));
  private final Supplier<Pose2d> targetPoseSupplier;
  private final DriveSubsystem drive;

  private final SwerveRequest.ApplyRobotVelocity robotSpeeds = new SwerveRequest.ApplyRobotVelocity();

  public DriveToPosePIDCommand(DriveSubsystem drive, Supplier<Pose2d> targetPoseSupplier) {
    addRequirements(drive);
    this.drive = drive;
    this.targetPoseSupplier = targetPoseSupplier;
    xController.setTolerance(DriveConstants.AUTO_ALIGN_NORM_TOLERANCE);
    yController.setTolerance(DriveConstants.AUTO_ALIGN_NORM_TOLERANCE);
    angleController.setTolerance(Units.degreesToRadians(1.5));
    angleController.enableContinuousInput(-Math.PI, Math.PI);
  }

  @Override
  public void initialize() {
    angleController.reset(RobotState.getGlobalPose().getRotation().getRadians());
  }

  @Override
  public void execute() {
    Pose2d currentPose = RobotState.getGlobalPose();
    Pose2d targetPose = targetPoseSupplier.get();

    double xError = currentPose.getX() - targetPose.getX();
    double yError = currentPose.getY() - targetPose.getY();

    double xSpeed = xController.calculate(FieldUtils.getFlipped() * xError, 0.0);
    double ySpeed = yController.calculate(FieldUtils.getFlipped() * yError, 0.0);
    double omega = angleController.calculate(
        currentPose.getRotation().getRadians(), targetPose.getRotation().getRadians());

    ChassisVelocities speeds = new ChassisVelocities(xSpeed, ySpeed, omega);

    drive.setControl(
        robotSpeeds.withVelocity(
            speeds.toRobotRelative(
                FieldUtils.isRedAlliance()
                    ? RobotState.getGlobalPose().getRotation()
                    : RobotState.getGlobalPose().getRotation())));
  }

  @Override
  public void end(boolean interrupt) {
    xController.reset();
    yController.reset();
    angleController.reset(RobotState.getGlobalPose().getRotation().getRadians());
  }

  @Override
  public boolean isFinished() {
    return xController.atSetpoint() && yController.atSetpoint() && angleController.atSetpoint();
  }

  public Trigger atSetpoint() {
    return new Trigger(
        () -> xController.atSetpoint() && yController.atSetpoint() && angleController.atSetpoint());
  }
}
