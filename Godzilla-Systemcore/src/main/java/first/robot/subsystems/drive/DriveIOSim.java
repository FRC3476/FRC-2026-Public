package first.robot.subsystems.drive;

import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.generated.GodzillaMassModel;
import first.robot.subsystems.drive.stability.GodzillaStability;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import first.lib.time.RobotTime;
import first.lib.util.simulation.MapleSimSwerveDrivetrain;
import first.robot.RobotState;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.system.DCMotor;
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
  private static final double kSimLoopPeriod = 0.005; // 5 ms
  private Notifier simNotifier = null;
  private double lastSimTime;
  public MapleSimSwerveDrivetrain mapleSimSwerveDrivetrain = null;

  /** Called on the sim thread after each maple-sim physics step with the true chassis pose and field velocity. */
  public interface SimPhysicsListener {
    void step(double timestampSeconds, Pose2d pose, ChassisVelocities fieldVelocity);
  }

  private volatile SimPhysicsListener simPhysicsListener = null;

  public void setSimPhysicsListener(SimPhysicsListener listener) {
    simPhysicsListener = listener;
  }

  Pose2d lastConsumedPose = null;
  Consumer<SwerveDriveState> simTelemetryConsumer = swerveDriveState -> {
    // Protect at init
    if (simRobotState == null) {
      return;
    }

    if (DriveConstants.useMapleSim && mapleSimSwerveDrivetrain != null) {
      swerveDriveState.Pose = mapleSimSwerveDrivetrain.mapleSimDrive.getSimulatedDriveTrainPose();
    }
    simRobotState.addOdometryMeasurement(
        RobotTime.getTimestampSeconds(), swerveDriveState.Pose);
    telemetryConsumer_.accept(swerveDriveState);
  };

  public DriveIOSim(
      RobotState robotState,
      SwerveDrivetrainConstants driveTrainConstants,
      @SuppressWarnings("rawtypes") SwerveModuleConstants... modules) {
    super(robotState, driveTrainConstants, modules);
    this.simRobotState = robotState;

    // Rewrite the telemetry consumer with a consumer for sim
    registerTelemetry(simTelemetryConsumer);
    startSimThread();
  }

  @SuppressWarnings("unchecked")
  public void startSimThread() {
    if (DriveConstants.useMapleSim) {
      mapleSimSwerveDrivetrain = new MapleSimSwerveDrivetrain(
          Units.Seconds.of(kSimLoopPeriod),
          Units.Kilograms.of(GodzillaMassModel.TOTAL_MASS_KG),
          Units.Inches.of(DriveConstants.kBumperWidthInches),
          Units.Inches.of(DriveConstants.kBumperLengthInches),
          DCMotor.getKrakenX60(DriveConstants.kDriveMotorCount),
          DCMotor.getKrakenX60(DriveConstants.kDriveMotorCount),
          GodzillaStability.WHEEL_MU,
          getModuleLocations(),
          getPigeon2(),
          getModules(),
          SimTunerConstants.FrontLeft,
          SimTunerConstants.FrontRight,
          SimTunerConstants.BackLeft,
          SimTunerConstants.BackRight);
      mapleSimSwerveDrivetrain.setChassisMassAndInertia(GodzillaMassModel.TOTAL_MASS_KG,
          GodzillaMassModel.TOTAL_IZZ_KG_METERS_SQUARED);
      simNotifier = new Notifier(() -> {
        mapleSimSwerveDrivetrain.update();
        SimPhysicsListener listener = simPhysicsListener;
        if (listener != null) {
          var maple = mapleSimSwerveDrivetrain.mapleSimDrive;
          listener.step(RobotTime.getTimestampSeconds(), maple.getSimulatedDriveTrainPose(),
              maple.getDriveTrainSimulatedChassisVelocitiesFieldRelative());
        }
      });
    } else {
      lastSimTime = Utils.getCurrentTimeSeconds();
      simNotifier = new Notifier(
          () -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - lastSimTime;
            lastSimTime = currentTime;
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
          });
    }
    simNotifier.startPeriodic(kSimLoopPeriod);
  }

  public void resetOdometry(Pose2d pose) {
    if (DriveConstants.useMapleSim && mapleSimSwerveDrivetrain != null) {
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

  public MapleSimSwerveDrivetrain getMapleSimDrive() {
    return mapleSimSwerveDrivetrain;
  }
}
