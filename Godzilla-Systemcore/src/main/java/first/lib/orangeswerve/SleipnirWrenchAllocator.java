package first.lib.orangeswerve;

import static org.wpilib.math.optimization.Constraints.eq;
import static org.wpilib.math.optimization.Constraints.ge;
import static org.wpilib.math.optimization.Constraints.le;

import org.wpilib.math.autodiff.Variable;
import org.wpilib.math.optimization.Problem;

/**
 * Minimax-utilisation wrench allocation with exact friction circles and drive-motor limits (Sleipnir, WPILib 2027).
 *
 * <pre>
 * min q + eps * sum |g_j|^2
 * s.t. sum_j F_j g_j = (Fx, Fy),  sum_j (r_j x F_j g_j) = Mz      (F_j = friction limit)
 *      |g_j|^2 &lt;= q                                            (friction circle, scaled by t)
 *      u^2 &lt;= q, u >= 0,  dMin_j u &lt;= F_j g_j . d_j &lt;= dMax_j u (drive limit along d_j, scaled by t)
 * </pre>
 *
 * where g_j = f_j / F_j and t = sqrt(q) is the worst per-wheel utilisation. All constraints are convex, and at the
 * optimum u = t, so this is the exact minimax over both limits. Utilisation is reported from the returned forces rather
 * than from q, and the solution is validated against the requested wrench. If the solve is degenerate, fails, or
 * doesn't hit the wrench, this falls back to the weighted least-squares stand-in, which is conservative (its
 * utilisation is never below the true minimum).
 *
 * <p>
 * Not thread-safe: it reuses one cached problem per wheel count and warm-starts each solve from the last.
 */
public final class SleipnirWrenchAllocator implements WrenchAllocator {
  private static final double MIN_CAP = 1e-6; // wheels with friction limit below this (newtons) carry no force
  private static final double REGULARIZATION = 1e-3;
  private static final double RESIDUAL_TOL = 1e-3; // fraction of total capacity

  private final WrenchAllocator fallback = new WeightedLeastSquares();
  private long solves; // Sleipnir solves since construction, for benchmarks

  /** Number of Sleipnir solves since construction (the expensive part of allocate and feasible). */
  public long solveCount() {
    return solves;
  }

  /**
   * The minimax allocation. A zero wrench returns zero forces without solving; fewer than two wheels with a friction
   * limit, or a failed or inaccurate solve, fall back to weighted least squares.
   */
  @Override
  public Result allocate(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters) {
    int n = wheels.length;
    if (Math.hypot(fxNewtons, fyNewtons) < 1e-9 && Math.abs(mzNewtonMeters) < 1e-9)
      return new Result(new double[2 * n], 0.0);

    int[] idx = new int[n];
    int m = 0;
    double capSum = 0, radius = 0;
    for (int j = 0; j < n; j++) {
      if (wheels[j].frictionNewtons() > MIN_CAP) {
        idx[m++] = j;
        capSum += wheels[j].frictionNewtons();
        radius += wheels[j].position().getNorm();
      }
    }
    if (m < 2)
      return fallback.allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters); // can't span (Fx, Fy, Mz)
    radius = Math.max(radius / m, 1e-3);

    Cached p = cached(m);
    for (int k = 0; k < m; k++) {
      WheelLimits w = wheels[idx[k]];
      double c = w.frictionNewtons() / capSum;
      double xr = w.position().getX() / radius, yr = w.position().getY() / radius;
      p.c[k].setValue(c);
      p.cx[k].setValue(c * xr);
      p.cy[k].setValue(c * yr);
      p.cCos[k].setValue(c * w.driveDirection().getCos());
      p.cSin[k].setValue(c * w.driveDirection().getSin());
      p.driveMax[k].setValue(w.driveMaxNewtons() / capSum);
      p.driveMin[k].setValue(w.driveMinNewtons() / capSum);
    }
    p.fx.setValue(fxNewtons / capSum);
    p.fy.setValue(fyNewtons / capSum);
    p.mz.setValue(mzNewtonMeters / (capSum * radius));
    p.problem.solve();
    solves++;

    double[] f = new double[2 * n];
    double sx = 0, sy = 0, smz = 0;
    for (int k = 0; k < m; k++) {
      int j = idx[k];
      double cap = wheels[j].frictionNewtons();
      double fxj = cap * p.gx[k].value(), fyj = cap * p.gy[k].value();
      if (!Double.isFinite(fxj) || !Double.isFinite(fyj)) {
        p.resetGuess(); // don't start the next solve from garbage
        return fallback.allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters);
      }
      f[2 * j] = fxj;
      f[2 * j + 1] = fyj;
      sx += fxj;
      sy += fyj;
      smz += wheels[j].position().getX() * fyj - wheels[j].position().getY() * fxj;
    }
    boolean hitsWrench = Math.abs(sx - fxNewtons) <= RESIDUAL_TOL * capSum
        && Math.abs(sy - fyNewtons) <= RESIDUAL_TOL * capSum
        && Math.abs(smz - mzNewtonMeters) <= RESIDUAL_TOL * capSum * radius;
    if (!hitsWrench) {
      p.resetGuess();
      return fallback.allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters);
    }
    return new Result(f, WrenchAllocator.utilization(wheels, f));
  }

  private final Cached[] cache = new Cached[8];

  /** The problem for m loaded wheels, built on first use. */
  private Cached cached(int m) {
    if (m >= cache.length)
      return new Cached(m); // more wheels than any drivetrain here: build fresh (never cached)
    if (cache[m] == null)
      cache[m] = new Cached(m);
    return cache[m];
  }

  /**
   * The allocation problem for m loaded wheels, built once with every number that changes per call as a parameter (a
   * non-decision {@link Variable} whose value is set before each solve). Each solve starts from the previous solution.
   * Saves rebuilding the expression graph each call (about 10% of the step's time, measured by
   * OrangeSwerveApplyBenchTest); Sleipnir still sets up its derivatives on every solve. Parameters must be
   * {@code new Variable()} then {@code setValue}: a {@code new Variable(double)} is a constant that Sleipnir folds in
   * when the problem is built, so later setValue calls are silently ignored (SleipnirWrenchAllocatorTest checks the
   * result against a fresh problem per call).
   */
  private static final class Cached {
    final Problem problem = new Problem();
    final Variable q, u;
    final Variable[] gx, gy, c, cx, cy, cCos, cSin, driveMax, driveMin;
    final Variable fx = new Variable(), fy = new Variable(), mz = new Variable();

    Cached(int m) {
      q = problem.decisionVariable();
      u = problem.decisionVariable();
      problem.subjectTo(ge(u, 0.0));
      problem.subjectTo(ge(q, u.times(u)));
      gx = new Variable[m];
      gy = new Variable[m];
      c = params(m);
      cx = params(m);
      cy = params(m);
      cCos = params(m);
      cSin = params(m);
      driveMax = params(m);
      driveMin = params(m);
      Variable sumX = new Variable(0.0), sumY = new Variable(0.0);
      Variable sumM = new Variable(0.0), reg = new Variable(0.0);
      for (int k = 0; k < m; k++) {
        gx[k] = problem.decisionVariable();
        gy[k] = problem.decisionVariable();
        sumX = sumX.plus(gx[k].times(c[k]));
        sumY = sumY.plus(gy[k].times(c[k]));
        sumM = sumM.plus(gy[k].times(cx[k])).minus(gx[k].times(cy[k])); // (x fy - y fx) / R
        Variable mag2 = gx[k].times(gx[k]).plus(gy[k].times(gy[k]));
        reg = reg.plus(mag2);
        problem.subjectTo(ge(q, mag2)); // q >= |g_k|^2
        // force along the rolling direction, scaled like the wrench
        Variable along = gx[k].times(cCos[k]).plus(gy[k].times(cSin[k]));
        problem.subjectTo(le(along, u.times(driveMax[k])));
        problem.subjectTo(ge(along, u.times(driveMin[k])));
      }
      problem.subjectTo(eq(sumX, fx));
      problem.subjectTo(eq(sumY, fy));
      problem.subjectTo(eq(sumM, mz));
      problem.minimize(q.plus(reg.times(REGULARIZATION)));
    }

    private static Variable[] params(int m) {
      Variable[] v = new Variable[m];
      for (int k = 0; k < m; k++)
        v[k] = new Variable();
      return v;
    }

    /** Starts the next solve from zero, as a fresh problem would. */
    void resetGuess() {
      q.setValue(0.0);
      u.setValue(0.0);
      for (int k = 0; k < gx.length; k++) {
        gx[k].setValue(0.0);
        gy[k].setValue(0.0);
      }
    }
  }

  /**
   * Feasibility with two solver-free shortcuts: feasible if the weighted least-squares point already respects every
   * limit, and infeasible if its friction utilization exceeds sqrt(m) (m = wheels with a friction limit), which bounds
   * the minimax optimum above 1. Only the band in between runs a Sleipnir solve, whose allocation is then returned.
   */
  @Override
  public Check check(WheelLimits[] wheels, double fxNewtons, double fyNewtons, double mzNewtonMeters) {
    if (Math.hypot(fxNewtons, fyNewtons) < 1e-9 && Math.abs(mzNewtonMeters) < 1e-9)
      return new Check(true, new Result(new double[2 * wheels.length], 0.0)); // what allocate returns
    Result ls = fallback.allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters);
    if (ls.utilization() <= 1.0)
      return new Check(true, null); // the least-squares point already respects every limit (not the minimax one)

    int m = 0;
    for (WheelLimits w : wheels)
      if (w.frictionNewtons() > MIN_CAP)
        m++;
    // Least squares minimises sum |g_j|^2, so its worst friction utilisation is at most sqrt(m) times the friction-only
    // minimax optimum, which in turn is at most the full optimum t*. If it exceeds sqrt(m), then t* > 1 and the wrench
    // is infeasible, with no solve needed. The 1% slack covers the stand-in's weight floor for lifted wheels. Only the
    // band between those two bounds reaches the solver.
    double lsFriction = WeightedLeastSquares.frictionUtilization(wheels, ls.forcesNewtons());
    if (!(lsFriction <= 1.01 * Math.sqrt(Math.max(m, 1))))
      return new Check(false, null);

    Result r = allocate(wheels, fxNewtons, fyNewtons, mzNewtonMeters);
    return new Check(r.utilization() <= 1.0, r);
  }
}
