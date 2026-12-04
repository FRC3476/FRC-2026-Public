package first.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * The {@code DriveIO} interface defines the input/output operations for the drivetrain. It provides methods to control
 * and monitor the swerve drive system.
 */
public interface DriveIO {

  @AutoLog
  class DriveIOInputs extends SwerveDriveState {
    public double gyroAngle = 0.0;
    public double gyroRoll = 0.0;
    public double gyroPitch = 0.0;
    public double gyroRollVelocity = 0.0;
    public double gyroPitchVelocity = 0.0;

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

  default Command applyRequest(
      Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
    return Commands.none();
  }

  default void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {}

  default void updateOperatorPerspective() {}

  default void setStateStdDevs(double xStd, double yStd, double rotStd) {}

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

  /** Module locations in the robot frame, in module order. */
  default Translation2d[] getModuleLocations() {
    return new Translation2d[0];
  }

  /** Rate at which the drivetrain's odometry thread applies requests, Hz. */
  default double getOdometryFrequency() {
    return 250.0;
  }

  /** The operator-perspective forward direction FieldCentric requests rotate driver input by. */
  default Rotation2d getOperatorForwardDirection() {
    return Rotation2d.ZERO;
  }

  /**
   * Gyro yaw rate (rad/s, CCW positive) for code running on the odometry thread. Backed by its own status signal, so it
   * never shares a StatusSignal object with the robot thread.
   */
  default DoubleSupplier createOdometryThreadYawRate() {
    return () -> 0.0;
  }
}
