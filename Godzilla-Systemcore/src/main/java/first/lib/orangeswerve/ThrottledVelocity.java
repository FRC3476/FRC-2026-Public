package first.lib.orangeswerve;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Rate-limited, stability-throttled velocity command, integrated in the world frame. Used by
 * {@link StabilityAwareRequest}, which calls {@link #plan}, finds the acceleration scale s, then {@link #commit}.
 *
 * <pre>
 *   plan:   a = clamp((v_target - v_applied) / dt)     // unscaled driver-feel demand
 *   commit: v_applied += s_eff * a * dt                // s from this cycle's stability/traction solve
 * </pre>
 *
 * Deceleration floor: when the demand opposes the current velocity, the effective acceleration is never below min(|a|,
 * floor), even if s = 0. Otherwise a robot already outside its stability margin would coast forever. The floor
 * deliberately exceeds the allocated wrench; the wheel-velocity loop supplies the difference. Keep zmpMarginMeters >=
 * h_com * floorDecelMetersPerSecondSquared / g so braking can't carry the ZMP from the margin boundary past the edge.
 * Not thread-safe: owned by the request's apply().
 */
public final class ThrottledVelocity {
  /** Default translational brake floor, m/s² (rough; about 0.05 g). */
  public static final double DEFAULT_FLOOR_DECEL_METERS_PER_SECOND_SQUARED = 0.5;
  /** Default rotational brake floor, rad/s² (rough). */
  public static final double DEFAULT_FLOOR_DECEL_RADIANS_PER_SECOND_SQUARED = 1.0;

  private final double maxLinAccel;
  private final double maxAngAccel;
  private final double floorDecelLin;
  private final double floorDecelAng;

  private double vx, vy, omega; // applied command: world-frame translation, yaw rate
  private double ax, ay, alpha; // this cycle's unscaled demand: world frame

  /**
   * @param maxLinearAccelMetersPerSecondSquared driver-feel cap on the translational demand's magnitude
   * @param maxAngularAccelRadiansPerSecondSquared driver-feel cap on the yaw demand
   * @param floorDecelMetersPerSecondSquared translational brake floor (see the class doc)
   * @param floorDecelRadiansPerSecondSquared rotational brake floor
   */
  public ThrottledVelocity(double maxLinearAccelMetersPerSecondSquared, double maxAngularAccelRadiansPerSecondSquared,
      double floorDecelMetersPerSecondSquared, double floorDecelRadiansPerSecondSquared) {
    this.maxLinAccel = maxLinearAccelMetersPerSecondSquared;
    this.maxAngAccel = maxAngularAccelRadiansPerSecondSquared;
    this.floorDecelLin = floorDecelMetersPerSecondSquared;
    this.floorDecelAng = floorDecelRadiansPerSecondSquared;
  }

  /** With the default brake floors. */
  public ThrottledVelocity(double maxLinearAccelMetersPerSecondSquared, double maxAngularAccelRadiansPerSecondSquared) {
    this(maxLinearAccelMetersPerSecondSquared, maxAngularAccelRadiansPerSecondSquared,
        DEFAULT_FLOOR_DECEL_METERS_PER_SECOND_SQUARED, DEFAULT_FLOOR_DECEL_RADIANS_PER_SECOND_SQUARED);
  }

  /** Re-sync to the measured robot (robot-relative velocities, as the drivetrain reports them). */
  public void reset(ChassisVelocities currentRobotRelative, Rotation2d heading) {
    double c = heading.getCos(), s = heading.getSin();
    vx = c * currentRobotRelative.vx - s * currentRobotRelative.vy;
    vy = s * currentRobotRelative.vx + c * currentRobotRelative.vy;
    omega = currentRobotRelative.omega;
    ax = ay = alpha = 0;
  }

  /**
   * Compute this cycle's unscaled, rate-limited acceleration demand. Does not move the applied velocity. A dt that is
   * NaN or under a microsecond gives zero demand.
   *
   * @param targetFieldRelative velocity target, world frame
   * @param dtSeconds this cycle's period
   */
  public void plan(ChassisVelocities targetFieldRelative, double dtSeconds) {
    if (dtSeconds < 1e-6 || Double.isNaN(dtSeconds)) {
      ax = ay = alpha = 0;
      return;
    }
    double dax = (targetFieldRelative.vx - vx) / dtSeconds;
    double day = (targetFieldRelative.vy - vy) / dtSeconds;
    double mag = Math.hypot(dax, day);
    if (mag > maxLinAccel) {
      double k = maxLinAccel / mag;
      dax *= k;
      day *= k;
    }
    ax = dax;
    ay = day;
    alpha = Math.clamp((targetFieldRelative.omega - omega) / dtSeconds, -maxAngAccel, maxAngAccel);
  }

  /**
   * Step the applied velocity by the scale just computed for the demand from {@link #plan}, raised to the brake floor
   * where the demand opposes the motion.
   *
   * @param scale acceleration scale s, clamped to [0, 1]; NaN counts as 0
   * @param dtSeconds the same period passed to {@link #plan}
   */
  public void commit(double scale, double dtSeconds) {
    if (dtSeconds < 1e-6 || Double.isNaN(dtSeconds))
      return;
    double s = Double.isNaN(scale) ? 0.0 : Math.clamp(scale, 0, 1);

    double sT = s, sR = s;
    double aMag = Math.hypot(ax, ay);
    if (aMag > 1e-9 && ax * vx + ay * vy < 0) { // demand opposes motion: braking
      sT = Math.clamp(floorDecelLin / aMag, sT, 1);
    }
    if (Math.abs(alpha) > 1e-9 && alpha * omega < 0) {
      sR = Math.clamp(floorDecelAng / Math.abs(alpha), sR, 1);
    }
    vx += sT * ax * dtSeconds; // a already points at the target and |a|*dtSeconds <= |target - v|, so this never
                               // overshoots it
    vy += sT * ay * dtSeconds;
    omega += sR * alpha * dtSeconds;
  }

  /** Velocity command in chassis axes, for the module kinematics. */
  public ChassisVelocities speeds(Rotation2d heading) {
    double c = heading.getCos(), s = heading.getSin();
    return new ChassisVelocities(c * vx + s * vy, -s * vx + c * vy, omega);
  }

  /** Unscaled world acceleration in chassis axes (omega field = yaw accel), for the stability solve. */
  public ChassisVelocities accel(Rotation2d heading) {
    double c = heading.getCos(), s = heading.getSin();
    return new ChassisVelocities(c * ax + s * ay, -s * ax + c * ay, alpha);
  }
}
