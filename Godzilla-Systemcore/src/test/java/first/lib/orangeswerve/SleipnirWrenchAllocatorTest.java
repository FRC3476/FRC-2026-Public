package first.lib.orangeswerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.math.optimization.Constraints.eq;
import static org.wpilib.math.optimization.Constraints.ge;
import static org.wpilib.math.optimization.Constraints.le;

import first.lib.orangeswerve.WrenchAllocator.WheelLimits;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.wpilib.math.autodiff.Variable;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.optimization.Problem;

/** The cached-problem allocator against a fresh problem per call (the original implementation), on random wrenches. */
class SleipnirWrenchAllocatorTest {
  static final Translation2d[] P = {new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3),
      new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)};

  /** The original allocate(): a fresh Problem with the numbers baked in. Returns utilization, or NaN if not valid. */
  static double[] fresh(WheelLimits[] wheels, double fx, double fy, double mz) {
    int m = wheels.length;
    double capSum = 0, radius = 0;
    for (WheelLimits w : wheels) {
      capSum += w.frictionNewtons();
      radius += w.position().getNorm();
    }
    radius /= m;
    double[] f = new double[2 * m];
    try (var problem = new Problem()) {
      Variable q = problem.decisionVariable();
      Variable u = problem.decisionVariable();
      problem.subjectTo(ge(u, 0.0));
      problem.subjectTo(ge(q, u.times(u)));
      Variable[] gx = new Variable[m], gy = new Variable[m];
      Variable sumX = new Variable(0.0), sumY = new Variable(0.0), sumM = new Variable(0.0), reg = new Variable(0.0);
      for (int k = 0; k < m; k++) {
        WheelLimits w = wheels[k];
        gx[k] = problem.decisionVariable();
        gy[k] = problem.decisionVariable();
        double c = w.frictionNewtons() / capSum;
        double xr = w.position().getX() / radius, yr = w.position().getY() / radius;
        sumX = sumX.plus(gx[k].times(c));
        sumY = sumY.plus(gy[k].times(c));
        sumM = sumM.plus(gy[k].times(c * xr)).minus(gx[k].times(c * yr));
        Variable mag2 = gx[k].times(gx[k]).plus(gy[k].times(gy[k]));
        reg = reg.plus(mag2);
        problem.subjectTo(ge(q, mag2));
        Variable along = gx[k].times(c * w.driveDirection().getCos()).plus(gy[k].times(c * w.driveDirection()
            .getSin()));
        problem.subjectTo(le(along, u.times(w.driveMaxNewtons() / capSum)));
        problem.subjectTo(ge(along, u.times(w.driveMinNewtons() / capSum)));
      }
      problem.subjectTo(eq(sumX, fx / capSum));
      problem.subjectTo(eq(sumY, fy / capSum));
      problem.subjectTo(eq(sumM, mz / (capSum * radius)));
      problem.minimize(q.plus(reg.times(1e-3)));
      problem.solve();
      for (int k = 0; k < m; k++) {
        f[2 * k] = wheels[k].frictionNewtons() * gx[k].value();
        f[2 * k + 1] = wheels[k].frictionNewtons() * gy[k].value();
      }
    }
    return f;
  }

  @Test
  void cachedMatchesFresh() {
    Random r = new Random(42);
    var alloc = new SleipnirWrenchAllocator();
    double worst = 0, worstU = 0;
    for (int trial = 0; trial < 200; trial++) {
      WheelLimits[] w = new WheelLimits[4];
      for (int j = 0; j < 4; j++) {
        double n = 50 + 250 * r.nextDouble();
        w[j] = new WheelLimits(P[j], Rotation2d.fromRadians(2 * Math.PI * r.nextDouble()), 1.2 * n,
            -(100 + 300 * r.nextDouble()), 100 + 300 * r.nextDouble());
      }
      double fx = 600 * (r.nextDouble() - 0.5), fy = 600 * (r.nextDouble() - 0.5), mz = 100 * (r.nextDouble() - 0.5);
      double[] ref = fresh(w, fx, fy, mz);
      double[] got = alloc.allocate(w, fx, fy, mz).forcesNewtons();
      double uRef = WrenchAllocator.utilization(w, ref), uGot = WrenchAllocator.utilization(w, got);
      for (int i = 0; i < 8; i++)
        worst = Math.max(worst, Math.abs(ref[i] - got[i]));
      worstU = Math.max(worstU, Math.abs(uRef - uGot));
    }
    System.out.printf("cached vs fresh: max |dF| %.4f N, max |dUtil| %.6f%n", worst, worstU);
    assertEquals(0.0, worstU, 1e-3);
  }
}
