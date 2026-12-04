package frc.robot.subsystems.drive.IO;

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
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.vision.VisionFieldPoseEstimate;
import java.util.function.Supplier;

/**
 * The {@code DriveIODisabled} class implements the {@link DriveIO} interface with NO OPs
 * for most functionality and sensible disabled defaults for others. It provides a disabled interface for the
 * swerve drive system.
 */
public class DriveIODisabled implements DriveIO {

    @Override
    public void updateOperatorPerspective() {
        // NO OP
    }

    @Override
    public void resetOdometry(Pose2d pose) {
        // NO OP
    }

    @Override
    public Command applyRequest(Supplier<SwerveRequest> requestSupplier, Subsystem subsystemRequired) {
        return Commands.none();
    }

    @Override
    public void addVisionMeasurement(VisionFieldPoseEstimate visionFieldPoseEstimate) {
        // NO OP
    }

    @Override
    public void setStateStdDevs(double xStd, double yStd, double rotStd) {
        // NO OP
    }

    @Override
    public void setStateStdDevs(Matrix<N3, N1> stateStdDevs) {
        // NO OP
    }

    @Override
    public void setControl(SwerveRequest request) {
        // NO OP
    }

    @Override
    public void readInputs(DriveIOInputs inputs) {
        // NO OP
    }

    @Override
    public void logModules(SwerveDriveState driveState) {
        // NO OP
    }

    @Override
    public void runCharacterization(double volts) {
        // NO OP
    }

    @Override
    public double getFFCharacterizationVelocity() {
        return 0;
    }

    @Override
    public double[] getWheelRadiusCharacterizationPositions() {
        return new double[] {0, 0, 0, 0};
    }

    @Override
    public Rotation2d getRotation() {
        return Rotation2d.kZero;
    }
}
