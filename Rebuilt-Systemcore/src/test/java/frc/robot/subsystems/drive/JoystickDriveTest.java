package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.RobotState;
import frc.robot.game_util.FieldConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

class JoystickDriveTest {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final CapturingDriveIO io = new CapturingDriveIO();
  private XboxControllerSim controllerSim;
  private Drive drive;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setUp() {
    DriverStationSim.resetData();
    controllerSim = new XboxControllerSim(controller.getController());
    controller.getController().setLeftXDeadband(0.0);
    controller.getController().setLeftYDeadband(0.0);
    controller.getController().setRightXDeadband(0.0);
    controller.getController().setRightYDeadband(0.0);
    drive = new Drive(new RobotState(), io);
  }

  @AfterEach
  void cleanUp() {
    CommandScheduler.getInstance().unregisterSubsystem(drive);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @Test
  void leftStickHorizontalCommandsBothStrafeDirectionsInFieldRelativeMode() {
    Command command = fieldRelativeCommand();
    for (double leftX : new double[] {-1.0, -0.5, 0.5, 1.0}) {
      controllerSim.setLeftX(leftX);
      controllerSim.notifyNewData();
      command.execute();

      var request = assertInstanceOf(SwerveRequest.FieldCentric.class, io.request);
      assertEquals(0.0, request.VelocityX, 1e-9);
      assertEquals(expectedTranslation(-leftX), request.VelocityY, 1e-6);
      assertEquals(0.0, request.RotationalRate, 1e-9);
    }
  }

  @Test
  void leftStickHorizontalCommandsBothStrafeDirectionsInRobotRelativeMode() {
    Command command =
        drive.joystickDriveRobotRelative(
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX());
    for (double leftX : new double[] {-1.0, 1.0}) {
      controllerSim.setLeftX(leftX);
      controllerSim.notifyNewData();
      command.execute();

      var request = assertInstanceOf(SwerveRequest.RobotCentric.class, io.request);
      assertEquals(0.0, request.VelocityX, 1e-9);
      assertEquals(expectedTranslation(-leftX), request.VelocityY, 1e-6);
      assertEquals(0.0, request.RotationalRate, 1e-9);
    }
  }

  @Test
  void strafeRemainsIndependentOfForwardAndRotationInputs() {
    controllerSim.setLeftX(-1.0);
    controllerSim.setLeftY(-1.0);
    controllerSim.setRightX(1.0);
    controllerSim.notifyNewData();
    fieldRelativeCommand().execute();

    var request = assertInstanceOf(SwerveRequest.FieldCentric.class, io.request);
    assertEquals(DriveConstants.kDriveMaxSpeed, request.VelocityX, 1e-9);
    assertEquals(DriveConstants.kDriveMaxSpeed, request.VelocityY, 1e-9);
    assertEquals(-DriveConstants.kDriveMaxAngularRate, request.RotationalRate, 1e-9);
  }

  @Test
  void releasingStickClearsPreviousStrafeRequest() {
    Command command = fieldRelativeCommand();
    controllerSim.setLeftX(-1.0);
    controllerSim.notifyNewData();
    command.execute();

    controllerSim.setLeftX(0.03);
    controllerSim.notifyNewData();
    command.execute();

    var request = assertInstanceOf(SwerveRequest.FieldCentric.class, io.request);
    assertEquals(0.0, request.VelocityY, 1e-9);
  }

  @Test
  void autoRotateToHubFacesTheHubAndPublishesTheCtreHeadingSetpoint() {
    Translation2d pose = new Translation2d(2.0, 4.0);
    RobotState.updateGlobalPose(new Pose2d(pose, new Rotation2d()));
    Command command = drive.autoRotateToHub();
    command.initialize();
    command.execute();

    var request = assertInstanceOf(SwerveRequest.FieldCentricFacingAngle.class, io.request);
    assertEquals(0.0, request.VelocityX, 1e-9);
    assertEquals(0.0, request.VelocityY, 1e-9);
    assertEquals(SwerveRequest.ForwardPerspectiveValue.BlueAlliance, request.ForwardPerspective);
    assertEquals(
        SwerveRequest.TargetDirectionPerspectiveValue.BlueAlliance,
        request.TargetDirectionPerspective);
    Translation2d hub = FieldConstants.Hub.blueHubCenter2d;
    double expectedHeading = Math.atan2(pose.getY() - hub.getY(), pose.getX() - hub.getX());
    assertEquals(expectedHeading, request.TargetDirection.getRadians(), 1e-9);

    assertFalse(drive.isAutoAlignAtSetpoint());
    request.HeadingController.calculate(expectedHeading, expectedHeading, 1.0);
    assertTrue(drive.isAutoAlignAtSetpoint());

    command.end(false);
    assertFalse(drive.isAutoAlignAtSetpoint());
  }

  @Test
  void autoRotateToHubAndXWheelBrakesOnceTheCtreHeadingIsAtSetpoint() {
    Translation2d pose = new Translation2d(2.0, 4.0);
    Translation2d hub = FieldConstants.Hub.blueHubCenter2d;
    double targetHeading = Math.atan2(pose.getY() - hub.getY(), pose.getX() - hub.getX());
    RobotState.updateGlobalPose(new Pose2d(pose, new Rotation2d()));
    Command command = drive.autoRotateToHubAndXWheel();
    command.initialize();
    command.execute();

    var facing = assertInstanceOf(SwerveRequest.FieldCentricFacingAngle.class, io.request);
    assertEquals(targetHeading, facing.TargetDirection.getRadians(), 1e-9);
    assertFalse(drive.isAutoAlignAtSetpoint());

    RobotState.updateGlobalPose(new Pose2d(pose, new Rotation2d(targetHeading)));
    facing.HeadingController.calculate(targetHeading, targetHeading, 1.0);
    command.execute();

    assertInstanceOf(SwerveRequest.SwerveDriveBrake.class, io.request);
    assertTrue(drive.isAutoAlignAtSetpoint());

    RobotState.updateGlobalPose(new Pose2d(pose, new Rotation2d()));
    command.execute();

    assertInstanceOf(SwerveRequest.FieldCentricFacingAngle.class, io.request);
    assertFalse(drive.isAutoAlignAtSetpoint());

    command.end(false);
    assertFalse(drive.isAutoAlignAtSetpoint());
  }

  private Command fieldRelativeCommand() {
    return drive.joystickDrive(
        () -> -controller.getLeftY(),
        () -> -controller.getLeftX(),
        () -> -controller.getRightX(),
        () -> -controller.getRightY(),
        null); // The command does not use RobotContainer; no hardware is constructed.
  }

  private static double expectedTranslation(double input) {
    double magnitude = (Math.abs(input) - 0.05) / 0.95;
    return Math.copySign(magnitude * magnitude * DriveConstants.kDriveMaxSpeed, input);
  }

  private static class CapturingDriveIO implements DriveIO {
    SwerveRequest request;

    @Override
    public void setControl(SwerveRequest request) {
      this.request = request;
    }
  }
}
