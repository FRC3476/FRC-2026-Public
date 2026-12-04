package first.robot.field.varc;

import first.robot.field.FieldUtils;
import first.robot.RobotState;
import org.wpilib.math.geometry.Rotation2d;

public class HPSTagTracker extends TargetAngleTracker {
  private Rotation2d rotationTarget = Rotation2d.ZERO;
  private double distanceMeters = 0.0;

  public void update() {
    rotationTarget = FieldUtils.getClosestHPSTag().pose().getRotation().toRotation2d();
    distanceMeters = RobotState.getGlobalPose()
        .getTranslation()
        .getDistance(FieldUtils.getClosestHPSTag().pose().toPose2d().getTranslation());
  }

  public Rotation2d getRotationTarget() {
    return rotationTarget;
  }

  public double getDistanceMeters() {
    return distanceMeters;
  }
}
