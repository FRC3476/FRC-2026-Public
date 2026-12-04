package first.lib.orangeswerve;

import java.util.ArrayDeque;
import java.util.Arrays;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

/**
 * Detection only: per-wheel skid (gyro-free rigid-body fit with outlier dropping), a gyro cross-check, and a pose-drift
 * check against the drivetrain's fused pose estimate.
 *
 * <p>
 * The drift check keeps its own dead-reckoned position from the slip-robust wheel velocity, which vision never
 * corrects. Then (fused pose - own odometry) = constant offset + accumulated vision corrections, and the slope of that
 * over a short window is the drift rate. Like any vision-derived signal it is blind while no tags are being fused, and
 * its sensitivity scales with how much the estimator trusts vision.
 *
 * <p>
 * Single-threaded use from the drivetrain thread; methods are synchronized so reset() can be called from elsewhere.
 */
public class SkidDetector {
  private static final double WHEEL_RESIDUAL_THRESHOLD = 0.35; // per-wheel outlier cutoff
  private static final int MIN_ACTIVE_WHEELS = 2; // below this the fit is unreliable
  private static final double GYRO_MISMATCH_THRESHOLD = 0.5; // wheel-fit omega vs gyro
  private static final double DRIFT_ON = 0.25; // sustained pose drift: flag on
  private static final double DRIFT_OFF = 0.15; // ...and clear below this (hysteresis)
  private static final double WINDOW = 1.0; // slope-fit window
  private static final double MIN_SPAN = 0.4;
  private static final int MIN_SAMPLES = 8;
  private static final double SAMPLE_PERIOD = 0.05; // decimate the window to ~20 Hz
  private static final double JUMP_REANCHOR = 0.5; // a step this big is a reset, not drift
  private static final double MAX_INTEGRATION_DT = 0.1; // longer gap: re-anchor instead of integrating

  private final Translation2d[] modulePositions; // chassis frame, same order as module velocities

  private double latestImuYawRate = 0.0;

  private boolean anchored = false;
  private Translation2d ownPos = Translation2d.ZERO;
  private double lastTs = Double.NaN;
  private Translation2d lastErr = null;
  private double lastSampleTs = Double.NaN;

  private record ErrSample(double t, double x, double y) {
  }

  private final ArrayDeque<ErrSample> window = new ArrayDeque<>();
  private double poseDriftRate = 0.0;
  private boolean globalSkid = false;

  private double[] mvx = new double[0], mvy = new double[0]; // scratch: measured wheel velocities

  /** @param modulePositions wheel contact positions in the chassis frame, in the same order as the module velocities */
  public SkidDetector(Translation2d[] modulePositions) {
    this.modulePositions = modulePositions.clone();
  }

  /** Restart the drift check; it re-anchors to the fused pose on the next updateModules. */
  public synchronized void reset() {
    anchored = false;
    lastTs = Double.NaN;
    lastErr = null;
    lastSampleTs = Double.NaN;
    window.clear();
    poseDriftRate = 0.0;
    globalSkid = false;
  }

  /**
   * Cache the latest gyro yaw rate (rad/s, CCW positive). Call just before updateModules in the same cycle. The
   * timestamp is currently unused.
   */
  public synchronized void updateImu(double timestampSeconds, double yawRateRadiansPerSecond) {
    latestImuYawRate = yawRateRadiansPerSecond;
  }

  /**
   * Run all three checks on this cycle's module telemetry: fit the chassis velocity to the wheels, dropping outliers
   * past the residual threshold one at a time; compare the fitted yaw rate with the gyro from {@link #updateImu}; and
   * advance the pose-drift check.
   *
   * @param timestampSeconds drivetrain-timebase timestamp of this cycle
   * @param states current module velocities, same order as the module positions
   * @param fusedPose the drivetrain's fused (odometry + vision) pose estimate for this cycle
   * @return this cycle's report
   */
  public synchronized SkidReport updateModules(double timestampSeconds, SwerveModuleVelocity[] states,
      Pose2d fusedPose) {
    int n = states.length;
    if (mvx.length != n) {
      mvx = new double[n];
      mvy = new double[n];
    }
    for (int j = 0; j < n; j++) {
      mvx[j] = states[j].velocity * states[j].angle.getCos();
      mvy[j] = states[j].velocity * states[j].angle.getSin();
    }

    // (a) Gyro-free fit of (vx, vy, omega) over the active set; drop the worst outlier and refit.
    boolean[] active = new boolean[n];
    Arrays.fill(active, true);
    int count = n;
    ChassisFit fullFit = fit(active);
    ChassisFit fit = fullFit;
    while (fit != null && count > MIN_ACTIVE_WHEELS) {
      int worst = -1;
      double worstRes = WHEEL_RESIDUAL_THRESHOLD;
      for (int j = 0; j < n; j++) {
        if (active[j] && fit.residual[j] > worstRes) {
          worstRes = fit.residual[j];
          worst = j;
        }
      }
      if (worst == -1)
        break;
      active[worst] = false;
      count--;
      fit = fit(active);
    }

    boolean degenerate = fit == null;
    boolean[] skid = new boolean[n];
    for (int j = 0; j < n; j++)
      skid[j] = !active[j];
    int flagged = n - count;

    // (b) Does the omega from the trusted wheels agree with the gyro? And the all-wheels check, which catches
    // "everything slipping together" in yaw.
    double activeOmega = degenerate ? 0.0 : fit.omega;
    boolean agrees = !degenerate && Math.abs(activeOmega - latestImuYawRate) < GYRO_MISMATCH_THRESHOLD;
    boolean gyroMismatch = fullFit == null
        || Math.abs(fullFit.omega - latestImuYawRate) >= GYRO_MISMATCH_THRESHOLD;
    boolean lowConfidence = degenerate || count <= MIN_ACTIVE_WHEELS;
    Translation2d robustVel = degenerate ? new Translation2d() : new Translation2d(fit.vx, fit.vy);

    // (c) Pose-drift check against the fused estimate.
    trackDrift(timestampSeconds, robustVel, degenerate, fusedPose);

    return new SkidReport(skid, flagged, activeOmega, agrees, gyroMismatch,
        globalSkid, poseDriftRate, robustVel, lowConfidence);
  }

  /**
   * Advance the drift check: dead-reckon the own position from the robust velocity (re-anchoring after a long gap or a
   * jump in the fused pose), sample (fused - own) at about 20 Hz into the window, and update the drift rate and the
   * globalSkid flag with hysteresis.
   */
  private void trackDrift(double ts, Translation2d robustVel, boolean degenerate, Pose2d fusedPose) {
    Translation2d fused = fusedPose.getTranslation();
    if (!anchored) {
      reanchor(fused);
    } else if (!Double.isNaN(lastTs)) {
      double dt = ts - lastTs;
      if (dt > MAX_INTEGRATION_DT) {
        reanchor(fused); // gap: dead-reckoning would fall behind and look like drift
      } else if (dt > 0 && !degenerate) {
        ownPos = ownPos.plus(robustVel.times(dt).rotateBy(fusedPose.getRotation()));
      }
    }
    lastTs = ts;

    Translation2d err = fused.minus(ownPos);
    if (lastErr != null && err.minus(lastErr).getNorm() > JUMP_REANCHOR) {
      reanchor(fused); // a pose reset or a huge one-shot correction, not skid
      err = Translation2d.ZERO;
    }
    lastErr = err;

    if (Double.isNaN(lastSampleTs) || ts - lastSampleTs >= SAMPLE_PERIOD) {
      lastSampleTs = ts;
      window.addLast(new ErrSample(ts, err.getX(), err.getY()));
      while (ts - window.peekFirst().t() > WINDOW)
        window.removeFirst();
      poseDriftRate = windowDriftRate();
      if (poseDriftRate > DRIFT_ON)
        globalSkid = true;
      else if (poseDriftRate < DRIFT_OFF)
        globalSkid = false;
    }
  }

  /** Restart the dead reckoning at the fused position and clear the drift window. */
  private void reanchor(Translation2d fused) {
    anchored = true;
    ownPos = fused;
    lastErr = null;
    lastSampleTs = Double.NaN;
    window.clear();
    poseDriftRate = 0.0;
    globalSkid = false;
  }

  /** Least-squares slope magnitude of (fused - own) over the window, in m/s. */
  private double windowDriftRate() {
    int n = window.size();
    if (n < MIN_SAMPLES)
      return 0.0;
    if (window.peekLast().t() - window.peekFirst().t() < MIN_SPAN)
      return 0.0;
    double tm = 0, xm = 0, ym = 0;
    for (ErrSample s : window) {
      tm += s.t();
      xm += s.x();
      ym += s.y();
    }
    tm /= n;
    xm /= n;
    ym /= n;
    double stt = 0, stx = 0, sty = 0;
    for (ErrSample s : window) {
      double dt = s.t() - tm;
      stt += dt * dt;
      stx += dt * (s.x() - xm);
      sty += dt * (s.y() - ym);
    }
    if (stt < 1e-9)
      return 0.0;
    return Math.hypot(stx / stt, sty / stt);
  }

  /**
   * Least-squares fit of the chassis velocity (vx, vy, omega) to the active wheels' measured velocities, using the
   * rigid-body model {@code vjx = vx - omega y_j, vjy = vy + omega x_j}. Residuals are computed for every wheel, active
   * or not.
   *
   * @return the fit, or null if the active wheels can't determine it (fewer than two, or singular)
   */
  private ChassisFit fit(boolean[] active) {
    // Normal equations AtA * p = Atb, accumulated as scalars (AtA is symmetric):
    // [ n 0 -Sy ] [ Σ vx_j ]
    // [ 0 n Sx ] p = [ Σ vy_j ]
    // [ -Sy Sx Sxx ] [ Σ(-y_j vx_j + x_j vy_j) ]
    double n = 0, sx = 0, sy = 0, sxx = 0;
    double b0 = 0, b1 = 0, b2 = 0;
    for (int j = 0; j < active.length; j++) {
      if (!active[j])
        continue;
      double x = modulePositions[j].getX(), y = modulePositions[j].getY();
      n += 1;
      sx += x;
      sy += y;
      sxx += x * x + y * y;
      b0 += mvx[j];
      b1 += mvy[j];
      b2 += -y * mvx[j] + x * mvy[j];
    }

    Matrix<N3, N3> ata = MatBuilder.fill(Nat.N3(), Nat.N3(),
        n, 0, -sy,
        0, n, sx,
        -sy, sx, sxx);
    Vector<N3> atb = VecBuilder.fill(b0, b1, b2);

    // Too few or degenerate wheels -> no fit. This also keeps solve() away from (near-)singular matrices.
    if (Math.abs(ata.det()) < 1e-9)
      return null;

    Vector<N3> p = new Vector<>(ata.solve(atb));
    for (int i = 0; i < 3; i++) {
      if (!Double.isFinite(p.get(i)))
        return null;
    }

    double vx = p.get(0), vy = p.get(1), omega = p.get(2);
    double[] res = new double[active.length];
    for (int j = 0; j < active.length; j++) {
      double x = modulePositions[j].getX(), y = modulePositions[j].getY();
      res[j] = Math.hypot(vx - omega * y - mvx[j], vy + omega * x - mvy[j]);
    }
    return new ChassisFit(vx, vy, omega, res);
  }

  private record ChassisFit(double vx, double vy, double omega, double[] residual) {
  }

  /**
   * One cycle's skid detection result.
   *
   * @param wheelSkidding per-wheel flags, in module order: true if the wheel was dropped from the fit as an outlier
   * @param numWheelsFlagged number of dropped wheels
   * @param activeSetImpliedOmegaRadiansPerSecond yaw rate from the gyro-free fit after outlier removal (0 if
   *        degenerate)
   * @param activeSetAgreesWithGyro the surviving wheels' yaw rate is within the mismatch threshold of the gyro
   * @param gyroWheelMismatch the all-wheels fit disagrees with the gyro: catches yaw slip of all wheels together
   * @param globalSkid fused-pose drift flagged (slow, windowed, with hysteresis; blind without vision)
   * @param poseDriftRateMetersPerSecond the windowed drift rate of the fused pose against the wheel odometry
   * @param robustChassisVelocity chassis-axis translation velocity from the surviving wheels (zero if degenerate)
   * @param lowConfidence the fit is degenerate or down to the minimum wheel count; don't trust its velocity
   */
  public record SkidReport(
      boolean[] wheelSkidding,
      int numWheelsFlagged,
      double activeSetImpliedOmegaRadiansPerSecond,
      boolean activeSetAgreesWithGyro,
      boolean gyroWheelMismatch,
      boolean globalSkid,
      double poseDriftRateMetersPerSecond,
      Translation2d robustChassisVelocity,
      boolean lowConfidence) {
    public SkidReport {
      wheelSkidding = wheelSkidding.clone();
    }

    /** Per-wheel skid flags, in module order (a copy). */
    @Override
    public boolean[] wheelSkidding() {
      return wheelSkidding.clone();
    }
  }
}
