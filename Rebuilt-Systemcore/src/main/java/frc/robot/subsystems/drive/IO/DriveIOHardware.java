package frc.robot.subsystems.drive.IO;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.util.CTREUtil;
import frc.lib.util.RobotTime;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.drive.FuelRecoveryConstants;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.LinearAcceleration;

// import org.littletonrobotics.junction.Logger;

/**
 * The {@code DriveIOHardware} class implements the {@link DriveIO} interface using CTRE's
 * SwerveDrivetrain with TalonFX motors and CANcoders. It provides hardware-level control for the
 * swerve drive system.
 */
public class DriveIOHardware extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder>
    implements DriveIO {

  AtomicReference<SwerveDriveState> telemetryCache_ = new AtomicReference<>();

  private final StatusSignal<AngularVelocity> angularPitchVelocity;
  private final StatusSignal<AngularVelocity> angularRollVelocity;
  private final StatusSignal<AngularVelocity> angularYawVelocity;
  private final StatusSignal<Angle> roll;
  private final StatusSignal<Angle> pitch;
  private final StatusSignal<LinearAcceleration> accelerationX;
  private final StatusSignal<LinearAcceleration> accelerationY;

  // Supply current signals for power logging
  private final StatusSignal<Current> flDriveCurrent;
  private final StatusSignal<Current> frDriveCurrent;
  private final StatusSignal<Current> blDriveCurrent;
  private final StatusSignal<Current> brDriveCurrent;
  private final StatusSignal<Current> flSteerCurrent;
  private final StatusSignal<Current> frSteerCurrent;
  private final StatusSignal<Current> blSteerCurrent;
  private final StatusSignal<Current> brSteerCurrent;

  private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
  private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.ZERO;

  private boolean operatorPerspectiveApplied = false;
  private volatile double lastResetTimestamp = 0.0;
  private static final double RESET_VISION_SUPPRESSION_SECONDS = 0.5;

  private RobotState robotState_;

  public DriveIOHardware(
      RobotState robotState,
      SwerveDrivetrainConstants driveTrainConstants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(TalonFX::new, TalonFX::new, CANcoder::new, driveTrainConstants, 250.0, modules);
    this.robotState_ = robotState;

    angularPitchVelocity = getPigeon2().getAngularVelocityYWorld();
    angularRollVelocity = getPigeon2().getAngularVelocityXWorld();
    angularYawVelocity = getPigeon2().getAngularVelocityZWorld();
    roll = getPigeon2().getRoll();
    pitch = getPigeon2().getPitch();
    accelerationX = getPigeon2().getAccelerationX();
    accelerationY = getPigeon2().getAccelerationY();

    BaseStatusSignal.setUpdateFrequencyForAll(250, angularYawVelocity);
    BaseStatusSignal.setUpdateFrequencyForAll(
        100, angularPitchVelocity, angularRollVelocity, roll, pitch, accelerationX, accelerationY);

    // Configure supply current signals for power logging
    flDriveCurrent = getModule(0).getDriveMotor().getSupplyCurrent();
    frDriveCurrent = getModule(1).getDriveMotor().getSupplyCurrent();
    blDriveCurrent = getModule(2).getDriveMotor().getSupplyCurrent();
    brDriveCurrent = getModule(3).getDriveMotor().getSupplyCurrent();
    flSteerCurrent = getModule(0).getSteerMotor().getSupplyCurrent();
    frSteerCurrent = getModule(1).getSteerMotor().getSupplyCurrent();
    blSteerCurrent = getModule(2).getSteerMotor().getSupplyCurrent();
    brSteerCurrent = getModule(3).getSteerMotor().getSupplyCurrent();
    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        flDriveCurrent,
        frDriveCurrent,
        blDriveCurrent,
        brDriveCurrent,
        flSteerCurrent,
        frSteerCurrent,
        blSteerCurrent,
        brSteerCurrent);

    this.getOdometryThread().setThreadPriority(99);

    registerTelemetry(telemetryConsumer_);
  }

  @Override
  public void updateOperatorPerspective() {
    if (!operatorPerspectiveApplied || org.wpilib.driverstation.RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              allianceColor -> {
                setOperatorForwardDirection(
                    allianceColor == Alliance.RED
                        ? kRedAlliancePerspectiveRotation
                        : kBlueAlliancePerspectiveRotation);
                operatorPerspectiveApplied = true;
              });
    }
  }

  @Override
  public void resetOdometry(Pose2d pose) {
    lastResetTimestamp = Timer.getMonotonicTimestamp();
    super.resetPose(pose);
  }

  @Override
  public Command applyRequest(
      Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
    return Commands.run(() -> this.setControl(requestSupplier.get()), subsystemRequired);
  }

  @Override
  public void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {
    if (org.wpilib.driverstation.RobotState
        .isEnabled()) { // TODO: Consider whether we want to accept vision measurements in disabled
      if (RobotBase.isSimulation()) {
        if (visionFieldPoseEstimate.getTimestampSeconds()
            < lastResetTimestamp + RESET_VISION_SUPPRESSION_SECONDS) {
          return;
        }
      }
      if (visionFieldPoseEstimate.getVisionMeasurementStdDevs() == null) {
        super.addVisionMeasurement(
            visionFieldPoseEstimate.getVisionRobotPoseMeters(),
            // Removed Utils.fpgaToCurrentTime() and Utils.currentTimeToFPGATime(). Phoenix 6 and
            // WPILib use the same timebase on the Systemcore
            visionFieldPoseEstimate.getTimestampSeconds());
      } else {
        super.addVisionMeasurement(
            visionFieldPoseEstimate.getVisionRobotPoseMeters(),
            visionFieldPoseEstimate.getTimestampSeconds(),
            visionFieldPoseEstimate.getVisionMeasurementStdDevs());
      }
    }
  }

  @Override
  public void setStateStdDevs(double xStd, double yStd, double rotStd) {
    Matrix<N3, N1> stateStdDevs = VecBuilder.fill(xStd, yStd, rotStd);
    super.setStateStdDevs(stateStdDevs);
  }

  @Override
  public void setStateStdDevs(Matrix<N3, N1> stateStdDevs) {
    super.setStateStdDevs(stateStdDevs);
  }

  Consumer<SwerveDriveState> telemetryConsumer_ =
      swerveDriveState -> {
        telemetryCache_.set(swerveDriveState.clone());
        robotState_.addOdometryMeasurement(
            (RobotTime.getTimestampSeconds() - Utils.getCurrentTimeSeconds())
                + swerveDriveState.Timestamp,
            swerveDriveState.Pose);
      };

  @Override
  public void setControl(SwerveRequest request) {
    super.setControl(request);
  }

  @Override
  public void setDriveStatorCurrentLimit(double amps) {
    var limits =
        TunerConstants.driveInitialConfigs.CurrentLimits.clone()
            .withStatorCurrentLimitEnable(true)
            .withStatorCurrentLimit(amps);
    // Swerve initializes these caps from SlipCurrent. Both must follow the mode change
    // because this drivetrain uses TorqueCurrentFOC for closed-loop drive requests.
    var torque =
        TunerConstants.driveInitialConfigs.TorqueCurrent.clone()
            .withPeakForwardTorqueCurrent(amps)
            .withPeakReverseTorqueCurrent(-amps);
    for (var module : getModules()) {
      var motor = module.getDriveMotor();
      CTREUtil.applyConfiguration(motor, limits);
      CTREUtil.tryUntilOK(() -> motor.getConfigurator().apply(torque), motor.getDeviceID());
    }
  }

  @Override
  public void readInputs(DriveIOInputs inputs) {
    inputs.tiltValid = false;
    var telemetry = telemetryCache_.get();
    if (telemetry == null) return;
    inputs.fromSwerveDriveState(telemetry);
    var gyroRotation = inputs.Pose.getRotation();
    inputs.gyroAngle = gyroRotation.getDegrees();
    var measuredRobotRelativeChassisVelocities =
        getKinematics().toChassisVelocities(inputs.ModuleVelocities);
    var measuredFieldRelativeChassisVelocities =
        measuredRobotRelativeChassisVelocities.toFieldRelative(gyroRotation);
    var desiredRobotRelativeChassisVelocities =
        getKinematics().toChassisVelocities(inputs.ModuleTargets);
    var desiredFieldRelativeChassisVelocities =
        desiredRobotRelativeChassisVelocities.toFieldRelative(gyroRotation);

    // High-priority refresh for drive / pigeon signals.
    //
    // These signals are intentionally refreshed locally at a higher frequency
    // than the central CTREStatusSignalManager's refresh. Do NOT move these
    // into the central manager — drive code expects very fresh gyro/imu data
    // and will generate "stale" warnings if these are refreshed at a lower
    // frequency or out-of-band with the drivetrain telemetry.
    BaseStatusSignal.refreshAll(
        angularRollVelocity,
        angularPitchVelocity,
        angularYawVelocity,
        pitch,
        roll,
        accelerationX,
        accelerationY);

    double odometryAge = Utils.getCurrentTimeSeconds() - telemetry.Timestamp;
    inputs.tiltValid =
        freshTiltSignal(pitch)
            && freshTiltSignal(roll)
            && freshTiltSignal(angularPitchVelocity)
            && freshTiltSignal(angularRollVelocity)
            && odometryAge >= 0
            && odometryAge <= FuelRecoveryConstants.MAX_SAMPLE_AGE_SECONDS;

    // Refresh and read supply currents for power logging
    BaseStatusSignal.refreshAll(
        flDriveCurrent,
        frDriveCurrent,
        blDriveCurrent,
        brDriveCurrent,
        flSteerCurrent,
        frSteerCurrent,
        blSteerCurrent,
        brSteerCurrent);
    inputs.flDriveCurrentAmps = flDriveCurrent.getValueAsDouble();
    inputs.frDriveCurrentAmps = frDriveCurrent.getValueAsDouble();
    inputs.blDriveCurrentAmps = blDriveCurrent.getValueAsDouble();
    inputs.brDriveCurrentAmps = brDriveCurrent.getValueAsDouble();
    inputs.flSteerCurrentAmps = flSteerCurrent.getValueAsDouble();
    inputs.frSteerCurrentAmps = frSteerCurrent.getValueAsDouble();
    inputs.blSteerCurrentAmps = blSteerCurrent.getValueAsDouble();
    inputs.brSteerCurrentAmps = brSteerCurrent.getValueAsDouble();

    double timestamp = RobotTime.getTimestampSeconds();
    double rollRadsPerS = Units.degreesToRadians(angularRollVelocity.getValueAsDouble());
    inputs.gyroRollVelocity = rollRadsPerS;
    double pitchRadsPerS = Units.degreesToRadians(angularPitchVelocity.getValueAsDouble());
    inputs.gyroPitchVelocity = pitchRadsPerS;
    double yawRadsPerS = Units.degreesToRadians(angularYawVelocity.getValueAsDouble());
    // Trust gyro rate more than odometry.
    var fusedFieldRelativeChassisVelocities =
        new ChassisVelocities(
            measuredFieldRelativeChassisVelocities.vx,
            measuredFieldRelativeChassisVelocities.vy,
            yawRadsPerS);

    double pitchRads = Units.degreesToRadians(pitch.getValueAsDouble());
    inputs.gyroPitch = pitchRads;
    double rollRads = Units.degreesToRadians(roll.getValueAsDouble());
    inputs.gyroRoll = rollRads;
    double accelX = accelerationX.getValueAsDouble();
    double accelY = accelerationY.getValueAsDouble();
    robotState_.addDriveMotionMeasurements(
        timestamp,
        rollRadsPerS,
        pitchRadsPerS,
        yawRadsPerS,
        pitchRads,
        rollRads,
        accelX,
        accelY,
        desiredRobotRelativeChassisVelocities,
        desiredFieldRelativeChassisVelocities,
        measuredRobotRelativeChassisVelocities,
        measuredFieldRelativeChassisVelocities,
        fusedFieldRelativeChassisVelocities);
  }

  @Override
  public void logModules(SwerveDriveState driveState) {
    final String[] moduleNames = {"Drive/FL", "Drive/FR", "Drive/BL", "Drive/BR"};
    if (driveState.ModuleVelocities == null) return;
    for (int i = 0; i < getModules().length; i++) {
      Logger.recordOutput(
          moduleNames[i] + " Absolute Encoder Angle",
          getModule(i).getEncoder().getAbsolutePosition().getValueAsDouble() * 360);
      Logger.recordOutput(moduleNames[i] + " Steering Angle", driveState.ModuleVelocities[i].angle);
      Logger.recordOutput(
          moduleNames[i] + " Target Steering Angle", driveState.ModuleTargets[i].angle);
      Logger.recordOutput(
          moduleNames[i] + " Drive Velocity", driveState.ModuleVelocities[i].velocity);
      Logger.recordOutput(
          moduleNames[i] + " Target Drive Velocity", driveState.ModuleTargets[i].velocity);
    }
  }

  private static boolean freshTiltSignal(BaseStatusSignal signal) {
    double age = signal.getTimestamp().getLatency();
    return signal.getStatus().isOK()
        && age >= 0
        && age <= FuelRecoveryConstants.MAX_SAMPLE_AGE_SECONDS;
  }

  @Override
  public void runCharacterization(double volts) {
    // Use ApplyRobotSpeeds with OpenLoopVoltage to drive all modules straight
    var request =
        new SwerveRequest.ApplyRobotVelocity()
            .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

    // Calculate speeds that result in 'volts' being applied to each module
    // Since we want all modules to drive straight, use forward velocity only
    var speeds = new ChassisVelocities(volts, 0, 0);
    setControl(request.withVelocity(speeds));
  }

  @Override
  public double getFFCharacterizationVelocity() {
    // Return average velocity in rotations per second
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
      // Get drive motor velocity and convert to RPS
      var module = getModule(i);
      sum += module.getDriveMotor().getVelocity().getValueAsDouble();
    }
    return sum / 4.0;
  }

  @Override
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] positions = new double[4];
    for (int i = 0; i < 4; i++) {
      var module = getModule(i);
      // Get motor position in rotations, divide by gear ratio to get wheel rotations, convert to
      // radians
      double motorRotations = module.getDriveMotor().getPosition().getValueAsDouble();
      double wheelRotations = motorRotations / TunerConstants.kDriveGearRatio;
      positions[i] = Units.rotationsToRadians(wheelRotations);
    }
    return positions;
  }

  @Override
  public Rotation2d getRotation() {
    return getPigeon2().getRotation2d();
  }
}
