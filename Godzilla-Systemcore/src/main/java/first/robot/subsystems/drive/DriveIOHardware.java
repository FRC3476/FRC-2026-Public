package first.robot.subsystems.drive;

import java.util.function.DoubleSupplier;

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
import first.lib.time.RobotTime;
import first.robot.RobotState;
import first.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/**
 * The {@code DriveIOHardware} class implements the {@link DriveIO} interface using CTRE's SwerveDrivetrain with TalonFX
 * motors and CANcoders. It provides hardware-level control for the swerve drive system.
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

  private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
  private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.ZERO;

  private boolean operatorPerspectiveApplied = false;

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

  public void resetOdometry(Pose2d pose) {
    super.resetPose(pose);
  }

  public Command applyRequest(
      Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
    return Commands.run(() -> this.setControl(requestSupplier.get()), subsystemRequired);
  }

  public void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {
    if (org.wpilib.driverstation.RobotState.isEnabled()) {
      if (visionFieldPoseEstimate.getVisionMeasurementStdDevs() == null) {
        this.addVisionMeasurement(
            visionFieldPoseEstimate.getVisionRobotPoseMeters(),
            visionFieldPoseEstimate.getTimestampSeconds());
      } else {
        this.addVisionMeasurement(
            visionFieldPoseEstimate.getVisionRobotPoseMeters(),
            visionFieldPoseEstimate.getTimestampSeconds(),
            visionFieldPoseEstimate.getVisionMeasurementStdDevs());
      }
    }
  }

  public void setStateStdDevs(double xStd, double yStd, double rotStd) {
    Matrix<N3, N1> stateStdDevs = VecBuilder.fill(xStd, yStd, rotStd);
    this.setStateStdDevs(stateStdDevs);
  }

  Consumer<SwerveDriveState> telemetryConsumer_ = swerveDriveState -> {
    telemetryCache_.set(swerveDriveState.clone());
    robotState_.addOdometryMeasurement(
        (RobotTime.getTimestampSeconds() - Utils.getCurrentTimeSeconds())
            + swerveDriveState.Timestamp,
        swerveDriveState.Pose);
  };

  public void setControl(SwerveRequest request) {
    super.setControl(request);
  }

  @Override
  public void readInputs(DriveIOInputs inputs) {
    if (telemetryCache_.get() == null)
      return;
    inputs.fromSwerveDriveState(telemetryCache_.get());
    var gyroRotation = inputs.Pose.getRotation();
    inputs.gyroAngle = gyroRotation.getDegrees();
    ChassisVelocities measuredRobotRelativeChassisVelocities = getKinematics().toChassisVelocities(
        inputs.ModuleVelocities);
    ChassisVelocities measuredFieldRelativeChassisVelocities = measuredRobotRelativeChassisVelocities.toFieldRelative(
        gyroRotation);
    ChassisVelocities desiredRobotRelativeChassisVelocities = getKinematics().toChassisVelocities(inputs.ModuleTargets);
    ChassisVelocities desiredFieldRelativeChassisVelocities = desiredRobotRelativeChassisVelocities.toFieldRelative(
        gyroRotation);

    BaseStatusSignal.refreshAll(
        angularRollVelocity,
        angularPitchVelocity,
        angularYawVelocity,
        pitch,
        roll,
        accelerationX,
        accelerationY);

    double timestamp = RobotTime.getTimestampSeconds();
    double rollRadsPerS = Units.degreesToRadians(angularRollVelocity.getValueAsDouble());
    inputs.gyroRollVelocity = rollRadsPerS;
    double pitchRadsPerS = Units.degreesToRadians(angularPitchVelocity.getValueAsDouble());
    inputs.gyroPitchVelocity = pitchRadsPerS;
    double yawRadsPerS = Units.degreesToRadians(angularYawVelocity.getValueAsDouble());
    // Trust gyro rate more than odometry.
    var fusedFieldRelativeChassisVelocities = new ChassisVelocities(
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
    if (driveState.ModuleVelocities == null)
      return;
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

  @Override
  public void runCharacterization(double volts) {
    // Use ApplyRobotSpeeds with OpenLoopVoltage to drive all modules straight
    var request = new SwerveRequest.ApplyRobotVelocity()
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
      double wheelRotations = motorRotations / CompTunerConstants.kDriveGearRatio;
      positions[i] = Units.rotationsToRadians(wheelRotations);
    }
    return positions;
  }

  @Override
  public DoubleSupplier createOdometryThreadYawRate() {
    var yawRate = getPigeon2().getAngularVelocityZWorld().clone();
    return () -> Units.degreesToRadians(yawRate.refresh().getValueAsDouble());
  }

  @Override
  public Rotation2d getRotation() {
    return getPigeon2().getRotation2d();
  }
}
