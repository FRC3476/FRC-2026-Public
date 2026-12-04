package first.lib.orangeswerve;

import java.util.Arrays;
import java.util.Comparator;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;


/**
 * Pure physics on a (possibly tilted) contact plane for one fixed wheel layout. All plane coordinates are chassis-frame
 * x, y.
 */
public final class StabilityCalculator {
  private static final double EPS_FZ = 1e-3; // newtons

  private final Translation2d[] wheels; // in module order
  private final double[] stiffness; // normalised to mean 1
  private final Translation2d[] polygon; // wheels in CCW order around their centroid

  /**
   * @param wheels wheel contact positions in the chassis frame, in module order
   * @param stiffness per-wheel vertical stiffness; only ratios matter, all must be > 0
   */
  public StabilityCalculator(Translation2d[] wheels, double[] stiffness) {
    if (wheels.length != stiffness.length) {
      throw new IllegalArgumentException("wheels and stiffness must have the same length");
    }
    this.wheels = wheels.clone();
    double mean = Arrays.stream(stiffness).average().orElse(1.0);
    this.stiffness = Arrays.stream(stiffness).map(k -> k / mean).toArray();
    this.polygon = ccwOrder(wheels);
  }

  /**
   * Largest s in [0,1] keeping the ZMP inside the wheel polygon (chassis frame) shrunk by {@code marginMeters}, given
   * the support wrench at s = 0 and s = 1. Exact: the ZMP is (zx, zy) / fz with zx = -My and zy = Mx about the plane
   * origin (a floor force N at (x, y) gives Mx = y N, My = -x N), so each edge test c*fz(s) - n.(zx, zy)(s) >= 0 is
   * linear in s. Returns 0 if s = 0 is already degenerate/outside.
   */
  public double maxStableScale(SupportWrench w0, SupportWrench w1, double marginMeters) {
    double fz0 = w0.force().getZ(), zx0 = -w0.moment().getY(), zy0 = w0.moment().getX();
    double fz1 = w1.force().getZ(), zx1 = -w1.moment().getY(), zy1 = w1.moment().getX();
    if (fz0 <= EPS_FZ)
      return 0.0;
    double hi = 1.0;
    if (fz1 <= EPS_FZ)
      hi = (fz0 - EPS_FZ) / (fz0 - fz1);
    for (int i = 0; i < polygon.length; i++) {
      Translation2d p = polygon[i], q = polygon[(i + 1) % polygon.length];
      double dx = q.getX() - p.getX(), dy = q.getY() - p.getY();
      double len = Math.hypot(dx, dy);
      if (len < 1e-9)
        continue;
      double nx = dy / len, ny = -dx / len; // outward normal, CCW polygon
      double c = nx * p.getX() + ny * p.getY() - marginMeters;
      double g0 = c * fz0 - (nx * zx0 + ny * zy0);
      double g1 = c * fz1 - (nx * zx1 + ny * zy1);
      if (g0 < 0)
        return 0.0;
      if (g1 < 0)
        hi = Math.min(hi, g0 / (g0 - g1));
    }
    return Math.max(0.0, Math.min(1.0, hi));
  }

  /**
   * The zero-moment point on the plane (chassis-frame x, y) for a support wrench: (-My, Mx) / Fz about the plane
   * origin. Null when the floor carries no load ({@code Fz <= 0}).
   */
  public Translation2d zmp(SupportWrench w) {
    double fz = w.force().getZ();
    if (fz <= EPS_FZ)
      return null;
    return new Translation2d(-w.moment().getY() / fz, w.moment().getX() / fz);
  }

  /**
   * Signed distance (m) from the ZMP to the nearest edge of the wheel polygon: positive inside, negative outside (a
   * wheel would lift). Negative infinity when the floor carries no load.
   */
  public double zmpMargin(SupportWrench w) {
    Translation2d z = zmp(w);
    if (z == null)
      return Double.NEGATIVE_INFINITY;
    double margin = Double.POSITIVE_INFINITY;
    for (int i = 0; i < polygon.length; i++) {
      Translation2d p = polygon[i], q = polygon[(i + 1) % polygon.length];
      double dx = q.getX() - p.getX(), dy = q.getY() - p.getY();
      double len = Math.hypot(dx, dy);
      if (len < 1e-9)
        continue;
      double nx = dy / len, ny = -dx / len; // outward normal, CCW polygon
      margin = Math.min(margin, nx * (p.getX() - z.getX()) + ny * (p.getY() - z.getY()));
    }
    return margin;
  }

  /**
   * Per-wheel normal force from the rigid-plane compliance fit N_j = k_j (delta + a x'_j + b y'_j), with active-set
   * dropping (most negative wheel first). k only matters through ratios (normalised to mean 1). Terminates at 3 wheels
   * (exact); negatives there are clamped to 0, the tip limit keeps us away from them.
   */
  public double[] normalForces(SupportWrench w) {
    int total = wheels.length;
    double[] out = new double[total];
    double wEff = w.force().getZ();
    if (wEff <= EPS_FZ)
      return out;

    boolean[] active = new boolean[total];
    Arrays.fill(active, true);
    int n = total;
    while (true) {
      double ksum = 0, xbar = 0, ybar = 0;
      for (int j = 0; j < total; j++) {
        if (!active[j])
          continue;
        ksum += stiffness[j];
        xbar += stiffness[j] * wheels[j].getX();
        ybar += stiffness[j] * wheels[j].getY();
      }
      xbar /= ksum;
      ybar /= ksum;

      double ixx = 0, iyy = 0, ixy = 0; // k-weighted second moments about the k-weighted centroid
      for (int j = 0; j < total; j++) {
        if (!active[j])
          continue;
        double xp = wheels[j].getX() - xbar, yp = wheels[j].getY() - ybar;
        ixx += stiffness[j] * yp * yp;
        iyy += stiffness[j] * xp * xp;
        ixy += stiffness[j] * xp * yp;
      }
      Arrays.fill(out, 0.0);
      double det = iyy * ixx - ixy * ixy;
      if (Math.abs(det) < 1e-9) { // collinear active wheels: no plane to fit
        for (int j = 0; j < total; j++)
          if (active[j])
            out[j] = wEff * stiffness[j] / ksum;
        return out;
      }

      Translation3d m = w.momentAbout(xbar, ybar);
      double mx = m.getX(), my = m.getY();
      // sum N y' = Mx, sum N x' = -My => [Iyy Ixy; Ixy Ixx][a; b] = [-My; Mx]
      double a = (-my * ixx - ixy * mx) / det;
      double b = (iyy * mx + ixy * my) / det;

      int worst = -1;
      double worstVal = 0;
      for (int j = 0; j < total; j++) {
        if (!active[j])
          continue;
        out[j] = stiffness[j] * (wEff / ksum + a * (wheels[j].getX() - xbar) + b * (wheels[j].getY() - ybar));
        if (out[j] < worstVal) {
          worstVal = out[j];
          worst = j;
        }
      }

      if (worst == -1 || n <= 3) {
        for (int j = 0; j < total; j++)
          out[j] = Math.max(0.0, out[j]);
        return out;
      }
      active[worst] = false;
      n--;
    }
  }

  /** The points sorted counterclockwise by angle around their centroid (a convex polygon's vertices, in order). */
  private static Translation2d[] ccwOrder(Translation2d[] pts) {
    double cx = 0, cy = 0;
    for (Translation2d p : pts) {
      cx += p.getX();
      cy += p.getY();
    }
    final double fcx = cx / pts.length, fcy = cy / pts.length;
    Translation2d[] s = pts.clone();
    Arrays.sort(s, Comparator.comparingDouble(p -> Math.atan2(p.getY() - fcy, p.getX() - fcx)));
    return s;
  }
}
