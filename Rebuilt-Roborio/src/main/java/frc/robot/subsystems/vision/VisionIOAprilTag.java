package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIOAprilTag {
    @AutoLog
    public static class VisionIOAprilTagInputs {
        public boolean connected = false;

        public Pose3d[] aprilTagPoses = new Pose3d[0];
        public Pose3d[] invalidAprilTagPoses = new Pose3d[0];

        public int[] aprilTagIds = new int[0];
        public int[] invalidAprilTagIds = new int[0];

        public Pose3d[] poses = new Pose3d[0];
        public Pose3d[] invalidPoses = new Pose3d[0];

        public Pose3d[] singleTagPoses = new Pose3d[0];
        public Pose3d[] invalidSingleTagPoses = new Pose3d[0];
        public Pose3d[] multiTagPoses = new Pose3d[0];
        public Pose3d[] invalidMultiTagPoses = new Pose3d[0];

        public PoseObservation[] poseObservations = new PoseObservation[0];
        public PoseObservation[] invalidPoseObservations = new PoseObservation[0];

        public double[] visionAmbiguity = new double[0];
        public double[] invalidVisionAmbiguity = new double[0];
    }

    public default void updateInputs(VisionIOAprilTagInputs inputs) {}

    public default String getName() {
        return "";
    }

    public default Transform3d getRobotToCamera() {
        return Transform3d.kZero;
    }
}
