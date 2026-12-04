package first.robot.field.varc;

import first.robot.field.FieldUtils;
import first.robot.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class ReefTagTracker extends TargetAngleTracker {
  private double distanceMeters = 0;
  private Rotation2d rotationTarget = Rotation2d.ZERO;

  public void update() {
    Pose2d closestPose = FieldUtils.getClosestReef().tag.pose().toPose2d();
    rotationTarget = closestPose.getRotation(); // .plus(Rotation2d.PI);
    distanceMeters = closestPose.getTranslation().getDistance(RobotState.getGlobalPose().getTranslation());
  }

  public Rotation2d getRotationTarget() {
    return rotationTarget;
  }

  public double getDistanceMeters() {
    return distanceMeters;
  }
}
