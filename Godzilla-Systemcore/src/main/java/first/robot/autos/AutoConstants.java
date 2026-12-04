package first.robot.autos;

import org.wpilib.math.trajectory.TrapezoidProfile;

public class AutoConstants {
  public static final double kMaxvelocity = 3.6;
  public static final double kMaxAccelerationMetersPerSecondSquared = 1.74;
  public static final double kMaxAngularSpeedRadiansPerSecond = 6.5;
  public static final double kMaxAngularSpeedRadiansPerSecondSquared = 31.538;

  public static final double kPXYController = 5.0;
  public static final double kPLTEController = 3.0;
  public static final double kPCTEController = 6.0;
  public static final double kPThetaController = 5.0;

  public static final double kTranslationKa = 0.0;
  public static final double kMaxEndPathVelocity = 2.0; // m/s

  public static final double kTriggerTimeBeforeEnd = 0.8; // seconds

  // Constraint for the motion profiled robot angle controller
  public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
      kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
}
