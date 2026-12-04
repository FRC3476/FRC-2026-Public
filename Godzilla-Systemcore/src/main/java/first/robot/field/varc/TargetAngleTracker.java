package first.robot.field.varc;

import org.wpilib.math.geometry.Rotation2d;

public abstract class TargetAngleTracker {
  public abstract void update();

  public abstract Rotation2d getRotationTarget();

  public abstract double getDistanceMeters();
}
