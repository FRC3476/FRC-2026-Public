package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIOObjDetection {
    @AutoLog
    public static class VisionIOObjDetectionInputs {
        public boolean connected = false;

        public Pose3d[] objectPoses = new Pose3d[0];
        public Pose3d[] invalidObjectPoses = new Pose3d[0];
        public double[] objectTxs = new double[0];
        public int targetCount;
        public double avgTargetArea;
        public double maxTargetArea;
        public double minTargetArea;
    }

    public default void updateInputs(VisionIOObjDetectionInputs inputs) {}

    public default String getName() {
        return "";
    }

    public default Transform3d getRobotToCamera() {
        return Transform3d.kZero;
    }
}
