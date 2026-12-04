package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * The {@code DriveIO} interface defines the input/output operations for the drivetrain. It provides
 * methods to control and monitor the swerve drive system.
 */
public interface DriveIO {

  @AutoLog
  class DriveIOInputs extends SwerveDriveState {
    public double gyroAngle = 0.0;
    public double gyroRoll = 0.0;
    public double gyroPitch = 0.0;
    public double gyroRollVelocity = 0.0;
    public double gyroPitchVelocity = 0.0;
    // False for disconnected/stale IMU signals, disabled IO, and old logs without this field.
    public boolean tiltValid = false;

    // Supply current for each swerve module motor (amps)
    public double flDriveCurrentAmps = 0.0;
    public double flSteerCurrentAmps = 0.0;
    public double frDriveCurrentAmps = 0.0;
    public double frSteerCurrentAmps = 0.0;
    public double blDriveCurrentAmps = 0.0;
    public double blSteerCurrentAmps = 0.0;
    public double brDriveCurrentAmps = 0.0;
    public double brSteerCurrentAmps = 0.0;

    DriveIOInputs() {
      super(4);
      this.Pose = Pose2d.ZERO;
    }

    public void fromSwerveDriveState(SwerveDriveState stateIn) {
      this.Pose = stateIn.Pose;
      this.SuccessfulDaqs = stateIn.SuccessfulDaqs;
      this.FailedDaqs = stateIn.FailedDaqs;
      this.ModulePositions = stateIn.ModulePositions;
      this.ModuleVelocities = stateIn.ModuleVelocities;
      this.ModuleTargets = stateIn.ModuleTargets;
      this.Velocity = stateIn.Velocity;
      this.OdometryPeriod = stateIn.OdometryPeriod;
    }
  }

  default void readInputs(DriveIOInputs inputs) {}

  default void logModules(SwerveDriveState driveState) {}

  default void resetOdometry(Pose2d pose) {}

  default void setControl(SwerveRequest request) {}

  /** Update drive torque/stator limits while preserving the configured supply limit. */
  default void setDriveStatorCurrentLimit(double amps) {}

  default Command applyRequest(
      Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
    return Commands.none();
  }

  default void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {}

  default void updateOperatorPerspective() {}

  default void setStateStdDevs(double xStd, double yStd, double rotStd) {}

  default void setStateStdDevs(Matrix<N3, N1> stateStdDevs) {}

  /** Runs all modules at the specified voltage for characterization */
  default void runCharacterization(double volts) {}

  /** Returns average drive velocity in rotations/sec for FF characterization */
  default double getFFCharacterizationVelocity() {
    return 0.0;
  }

  /** Returns wheel positions in radians for all 4 modules [FL, FR, BL, BR] */
  default double[] getWheelRadiusCharacterizationPositions() {
    return new double[4];
  }

  /** Returns current gyro rotation */
  default Rotation2d getRotation() {
    return new Rotation2d();
  }
}
