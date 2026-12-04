package first.robot.field;

import first.lib.util.PoseUtils;
import first.robot.field.FieldConstants.AprilTagStruct;
import org.wpilib.math.geometry.Pose2d;

public record ReefPole(AprilTagStruct tag, double tagToReef) {
  public Pose2d getPose() {
    return PoseUtils.getParallelOffsetPose(tag.pose().toPose2d(), tagToReef);
  }

  public double getParallellError(Pose2d robotPose) {
    return PoseUtils.getParallelError(robotPose, tag.pose().toPose2d());
  }
}
