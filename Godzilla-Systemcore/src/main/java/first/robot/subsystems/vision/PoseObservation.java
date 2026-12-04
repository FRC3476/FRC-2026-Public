package first.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public record PoseObservation(
    Pose3d robotPose, double timestampSeconds, double ambiguity, int id, Matrix<N3, N1> stdDevs) {
}
