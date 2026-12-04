package first.lib.orangeswerve;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Distributes a required robot-frame wrench (Fx, Fy, Mz about the chassis origin) over per-wheel forces. */
public interface WrenchAllocator {
  /**
   * One wheel's force limits in the contact plane (chassis frame). The total force is limited by friction,
   * {@code |f| <= frictionNewtons}, and its component along the wheel's rolling direction by the drive motor,
   * {@code driveMinNewtons <= f . u <= driveMaxNewtons}. The sideways component comes from the tire's slip angle and is
   * limited only by friction. The constructor throws IllegalArgumentException if a limit has the wrong sign or is NaN.
   *
   * @param position contact position in the chassis frame
   * @param driveDirection the wheel's rolling direction u in the chassis frame
   * @param frictionNewtons friction limit, mu N; >= 0
   * @param driveMinNewtons most negative force the motor can apply along u; {@code <= 0}
   * @param driveMaxNewtons largest force the motor can apply along u; >= 0
   */
  record WheelLimits(Translation2d position, Rotation2d driveDirection, double frictionNewtons,
      double driveMinNewtons, double driveMaxNewtons) {
    public WheelLimits {
      if (!(frictionNewtons >= 0) || !(driveMinNewtons <= 0) || !(driveMaxNewtons >= 0)) {
        throw new IllegalArgumentException("need friction >= 0, driveMin <= 0 <= driveMax");
      }
    }

    /** The force component along the rolling direction. */
    double along(double fx, double fy) {
      return fx * driveDirection.getCos() + fy * driveDirection.getSin();
    }

    /** Worst of |f| / friction and the drive-direction component over its motor limit (<= 1 is within limits). */
    double utilization(double fx, double fy) {
      double p = along(fx, fy);
      double drive = p >= 0 ? ratio(p, driveMaxNewtons) : ratio(-p, -driveMinNewtons);
      return Math.max(ratio(Math.hypot(fx, fy), frictionNewtons), drive);
    }

    private static double ratio(double demand, double cap) {
      return cap > 1e-9 ? demand / cap : (demand > 1e-9 ? Double.POSITIVE_INFINITY : 0.0);
    }
  }

  /**
   * An allocation.
   *
   * @param forcesNewtons per-wheel forces [fx0, fy0, fx1, fy1, ...] in the robot frame, in wheel order (copied)
   * @param utilization the worst wheel's utilization; {@code <= 1} is feasible
   */
  record Result(double[] forcesNewtons, double utilization) {
    public Result {
      forcesNewtons = forcesNewtons.clone();
    }

    /** The per-wheel forces (a copy). */
    @Override
    public double[] forcesNewtons() {
      return forcesNewtons.clone();
    }
  }

  /**
   * Split the wrench over the wheels. The forces sum to the wrench even when that exceeds the limits, and the
   * utilization says by how much. If the wheel layout can't produce the wrench at all, the utilization is infinite.
   *
   * @param wheels each wheel's position and force limits
   * @param fxNewtons required force along chassis x
   * @param fyNewtons required force along chassis y
   * @param mzNewtonMeters required yaw moment about the chassis origin
   */
  Result allocate(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters);

  /** True if the wrench fits within every wheel's limits (minimax utilization {@code <= 1}). */
  default boolean feasible(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters) {
    return check(wheels, fxNewtons, fyNewtons, mzNewtonMeters).feasible();
  }

  /**
   * A feasibility answer, plus the {@link #allocate} result for the same wrench when the check computed it on the way
   * (null otherwise), so a caller that then needs the allocation for that wrench doesn't solve again.
   *
   * @param feasible true if the wrench fits within every wheel's limits
   * @param allocation the allocation for the same wrench, or null if the check didn't compute it
   */
  record Check(boolean feasible, Result allocation) {
  }

  /**
   * Like {@link #feasible}, also returning the allocation when it was computed. The default allocates and checks the
   * utilization; implementations may answer more cheaply when the answer is clear without a full solve.
   */
  default Check check(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters) {
    Result r = allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters);
    return new Check(r.utilization() <= 1.0, r);
  }

  /** The worst wheel utilization of a force layout [fx0, fy0, fx1, fy1, ...]. */
  static double utilization(WheelLimits[] wheels, double[] f) {
    double u = 0;
    for (int j = 0; j < wheels.length; j++) {
      u = Math.max(u, wheels[j].utilization(f[2 * j], f[2 * j + 1]));
    }
    return u;
  }

  /**
   * Stand-in: weighted min-norm solve, min sum |f_j|^2 / friction_j^2 subject to A f = w (closed form). It spreads load
   * in proportion to friction capacity, ignores the drive limits while solving (they are still counted in the reported
   * utilization), and does NOT minimise the max utilisation.
   */
  final class WeightedLeastSquares implements WrenchAllocator {
    @Override
    public Result allocate(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters) {
      int n = wheels.length;
      double[][] a = new double[3][2 * n];
      double[] d = new double[2 * n];
      for (int j = 0; j < n; j++) {
        Translation2d r = wheels[j].position();
        double cap = wheels[j].frictionNewtons();
        a[0][2 * j] = 1;
        a[1][2 * j + 1] = 1;
        a[2][2 * j] = -r.getY();
        a[2][2 * j + 1] = r.getX();
        d[2 * j] = d[2 * j + 1] = Math.max(cap * cap, 1e-9);
      }
      double[][] m = new double[3][3]; // A D A^T
      for (int i = 0; i < 3; i++)
        for (int k = 0; k < 3; k++)
          for (int c = 0; c < 2 * n; c++)
            m[i][k] += a[i][c] * d[c] * a[k][c];
      double[] lam = solve3(m, new double[] {fxNewtons, fyNewtons, mzNewtonMeters});
      double[] f = new double[2 * n];
      if (lam == null)
        return new Result(f, Double.POSITIVE_INFINITY);
      for (int c = 0; c < 2 * n; c++) {
        double s = 0;
        for (int i = 0; i < 3; i++)
          s += a[i][c] * lam[i];
        f[c] = d[c] * s;
      }
      return new Result(f, utilization(wheels, f));
    }

    /** The friction-only utilization of the least-squares point, for the solver-free infeasibility bound. */
    static double frictionUtilization(WheelLimits[] wheels, double[] f) {
      double u = 0;
      for (int j = 0; j < wheels.length; j++) {
        double mag = Math.hypot(f[2 * j], f[2 * j + 1]);
        double cap = wheels[j].frictionNewtons();
        u = Math.max(u, cap > 1e-9 ? mag / cap : (mag > 1e-9 ? Double.POSITIVE_INFINITY : 0.0));
      }
      return u;
    }
  }

  /** Solves the 3x3 system m x = b by Cramer's rule; null if m is (nearly) singular. */
  static double[] solve3(double[][] m, double[] b) {
    double det = det3(m);
    if (Math.abs(det) < 1e-12)
      return null;
    double[] x = new double[3];
    for (int c = 0; c < 3; c++) {
      double[][] t = {m[0].clone(), m[1].clone(), m[2].clone()};
      for (int r = 0; r < 3; r++)
        t[r][c] = b[r];
      x[c] = det3(t) / det;
    }
    return x;
  }

  private static double det3(double[][] m) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }
}
