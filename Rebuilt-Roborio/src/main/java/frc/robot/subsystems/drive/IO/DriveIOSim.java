package frc.robot.subsystems.drive.IO;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.util.RobotTime;
import frc.lib.util.simulation.MapleSimSwerveDrivetrain;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

/**
 * The {@code DriveIOSim} class extends {@link DriveIOHardware} to provide simulation-specific
 * functionality for the swerve drive system. It integrates with WPILib's simulation framework for
 * testing and development.
 */
public class DriveIOSim extends DriveIOHardware {

    private RobotState simRobotState = null;
    private static final double kSimLoopPeriod = 0.005; // 5 ms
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

    public DriveIOSim(
            RobotState robotState,
            SwerveDrivetrainConstants driveTrainConstants,
            @SuppressWarnings("rawtypes") SwerveModuleConstants... modules) {

        super(robotState, driveTrainConstants, MapleSimSwerveDrivetrain.regulateModuleConstantsForSimulation(modules));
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
                    Units.Pounds.of(DriveConstants.kRobotWeightPounds),
                    Units.Inches.of(DriveConstants.kBumperWidthInches),
                    Units.Inches.of(DriveConstants.kBumperLengthInches),
                    DriveConstants.kDriveMotorType.getDCMotor(DriveConstants.kDriveMotorCount),
                    DriveConstants.kSteerMotorType.getDCMotor(DriveConstants.kDriveMotorCount),
                    DriveConstants.kDriveMotorType.getSimMotorType(),
                    DriveConstants.kSteerMotorType.getSimMotorType(),
                    DriveConstants.kWheelCoefficientOfFriction,
                    getModuleLocations(),
                    getPigeon2(),
                    getModules(),
                    TunerConstants.FrontLeft,
                    TunerConstants.FrontRight,
                    TunerConstants.BackLeft,
                    TunerConstants.BackRight);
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
        simNotifier.startPeriodic(kSimLoopPeriod);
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
            Logger.recordOutput(
                    "Drive/Viz/SimPose", simRobotState.getLatestFieldToRobot().getValue());
        }
    }
}
