package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.util.sendable.SendableRegistry;
import frc.robot.RobotState;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

public class PoseArray implements Sendable {
    private final Supplier<List<Pose2d>> poseSupplier;

    public PoseArray(Supplier<List<Pose2d>> poseSupplier) {
        this.poseSupplier = poseSupplier;
        SendableRegistry.add(this, "PoseArray");
    }

    public static PoseArray fromPose3ds(Supplier<List<Pose3d>> poseSupplier) {
        return new PoseArray(() -> {
            List<Pose3d> poses = poseSupplier.get();
            List<Pose2d> pose2ds = new ArrayList<>();
            for (Pose3d pose : poses) {
                pose2ds.add(pose.toPose2d());
            }
            return pose2ds;
        });
    }

    @SuppressWarnings("unused")
    private double[] getXValues() {
        List<Pose2d> poses = poseSupplier.get();
        double[] xValues = new double[poses.size()];
        int index = 0;
        for (Pose2d pose : poses) {
            xValues[index] = pose.getX();
            index++;
        }
        return xValues;
    }

    @SuppressWarnings("unused")
    private double[] getYValues() {
        List<Pose2d> poses = poseSupplier.get();
        double[] yValues = new double[poses.size()];
        int index = 0;
        for (Pose2d pose : poses) {
            yValues[index] = pose.getY();
            index++;
        }
        return yValues;
    }

    private double[] getXYValues() {
        List<Pose2d> poses = poseSupplier.get();
        double[] xyValues = new double[(poses.size() * 2) + 3];
        Pose2d robotPose = RobotState.getGlobalPose();
        xyValues[0] = robotPose.getX();
        xyValues[1] = robotPose.getY();
        xyValues[2] = robotPose.getRotation().getRadians();
        int index = 3;
        for (Pose2d pose : poses) {
            xyValues[index] = pose.getX();
            index++;
            xyValues[index] = pose.getY();
            index++;
        }
        return xyValues;
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("PoseArray");
        builder.addDoubleArrayProperty("xy", this::getXYValues, null);
    }
}
