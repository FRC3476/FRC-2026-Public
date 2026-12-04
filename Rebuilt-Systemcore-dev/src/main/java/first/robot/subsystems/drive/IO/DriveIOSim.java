package first.robot.subsystems.drive.IO;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import first.lib.time.RobotTime;
import first.lib.util.simulation.MapleSimSwerveDrivetrain;
import first.robot.RobotState;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.drive.DriveConstants;

import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.Units;

/**
 * The {@code DriveIOSim} class extends {@link DriveIOHardware} to provide simulation-specific functionality for the
 * swerve drive system. It integrates with WPILib's simulation framework for testing and development.
 */
public class DriveIOSim extends DriveIOHardware {

  private RobotState simRobotState = null;
  private static final double SIM_LOOP_PERIOD = 0.005; // 5 ms
  private Notifier simNotifier = null;
  private double lastSimTime;

  private MapleSimSwerveDrivetrain mapleSimSwerveDrivetrain;

  Pose2d lastConsumedPose = null;
  Consumer<SwerveDriveState> simTelemetryConsumer = swerveDriveState -> {
    // Protect at init
    if (simRobotState == null) {
      return;
    }
    if (DriveConstants.useMapleSim) {
      swerveDriveState.Pose = mapleSimSwerveDrivetrain.mapleSimDrive.getSimulatedDriveTrainPose();
    }
    simRobotState.addOdometryMeasurement(RobotTime.getTimestampSeconds(), swerveDriveState.Pose);
    telemetryConsumer_.accept(swerveDriveState);
  };

  public DriveIOSim(RobotState robotState, SwerveDrivetrainConstants driveTrainConstants,
      @SuppressWarnings("rawtypes") SwerveModuleConstants... modules) {

    super(robotState, driveTrainConstants, MapleSimSwerveDrivetrain.regulateModuleConstantsForSimulation(modules));
    this.simRobotState = robotState;

    startSimThread();
    // Phoenix can invoke telemetry immediately, so initialize MapleSim before registering.
    registerTelemetry(simTelemetryConsumer);
  }

  @SuppressWarnings("unchecked")
  public void startSimThread() {
    if (DriveConstants.useMapleSim) {
      mapleSimSwerveDrivetrain = new MapleSimSwerveDrivetrain(Units.Seconds.of(SIM_LOOP_PERIOD),
          Units.Pounds.of(DriveConstants.ROBOT_WEIGHT_POUNDS), Units.Inches.of(DriveConstants.BUMPER_WIDTH_INCHES),
          Units.Inches.of(DriveConstants.BUMPER_LENGTH_INCHES),
          DriveConstants.DRIVE_MOTOR_TYPE.getDCMotor(DriveConstants.DRIVE_MOTOR_COUNT),
          DriveConstants.STEER_MOTOR_TYPE.getDCMotor(DriveConstants.DRIVE_MOTOR_COUNT),
          DriveConstants.DRIVE_MOTOR_TYPE.getSimMotorType(), DriveConstants.STEER_MOTOR_TYPE.getSimMotorType(),
          DriveConstants.WHEEL_COEFFICIENT_OF_FRICTION, getModuleLocations(), getPigeon2(), getModules(),
          TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft, TunerConstants.BackRight);
      simNotifier = new Notifier(() -> {
        mapleSimSwerveDrivetrain.update();
      });
    } else {
      lastSimTime = Utils.getCurrentTimeSeconds();
      simNotifier = new Notifier(() -> {
        final double currentTime = Utils.getCurrentTimeSeconds();
        double deltaTime = currentTime - lastSimTime;
        lastSimTime = currentTime;
        updateSimState(deltaTime, RobotController.getBatteryVoltage());
      });
    }
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }

  public MapleSimSwerveDrivetrain getDriveSimulation() {
    return mapleSimSwerveDrivetrain;
  }

  public void resetOdometry(Pose2d pose) {
    if (DriveConstants.useMapleSim) {
      mapleSimSwerveDrivetrain.mapleSimDrive.setSimulationWorldPose(pose);
      Timer.delay(0.05);
    }
    super.resetOdometry(pose);
  }

  @Override
  public void readInputs(DriveIOInputs inputs) {
    super.readInputs(inputs);

    // Handle the viz
    var pose = simRobotState.getLatestFieldToRobot();
    if (pose != null) {
      Logger.recordOutput("Drive/Viz/SimPose", simRobotState.getLatestFieldToRobot().getValue());
    }
  }
}
