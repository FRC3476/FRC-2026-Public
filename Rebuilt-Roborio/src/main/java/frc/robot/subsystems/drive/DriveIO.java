package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;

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
            this.Pose = Pose2d.kZero;
        }

        public void fromSwerveDriveState(SwerveDriveState stateIn) {
            this.Pose = stateIn.Pose;
            this.SuccessfulDaqs = stateIn.SuccessfulDaqs;
            this.FailedDaqs = stateIn.FailedDaqs;
            this.ModuleStates = stateIn.ModuleStates;
            this.ModuleTargets = stateIn.ModuleTargets;
            this.Speeds = stateIn.Speeds;
            this.OdometryPeriod = stateIn.OdometryPeriod;
        }
    }

    default void readInputs(DriveIOInputs inputs) {}

    default void logModules(SwerveDriveState driveState) {}

    default void resetOdometry(Pose2d pose) {}

    default void setControl(SwerveRequest request) {}

    default Command applyRequest(Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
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
