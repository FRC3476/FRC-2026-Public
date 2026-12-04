package frc.robot.commands;

import java.util.ArrayDeque;

/** A timestamp-based measurement window. No missing sample is substituted with zero. */
final class FlywheelVelocityWindow {
  private record Sample(double time, double velocity) {}

  record Statistics(
      double mean, double ripple, double slope, double rateHz, double minimum, double maximum) {
    double maxError(double target) {
      return Math.max(Math.abs(minimum - target), Math.abs(maximum - target));
    }
  }

  private final FlywheelAutoTuneConfig.Settling config;
  private final ArrayDeque<Sample> samples = new ArrayDeque<>();
  private double startedAt;
  private double lastTimestamp;
  private double stableSince = Double.NaN;
  private boolean invalid;

  FlywheelVelocityWindow(FlywheelAutoTuneConfig.Settling config) {
    this.config = config;
  }

  void reset(double now) {
    samples.clear();
    startedAt = now;
    lastTimestamp = now;
    stableSince = Double.NaN;
    invalid = false;
  }

  void add(double[] times, double[] velocities, double now) {
    if (times.length != velocities.length) {
      invalid = true;
      return;
    }
    for (int i = 0; i < times.length; i++) {
      double t = times[i];
      double v = velocities[i];
      if (!Double.isFinite(t) || !Double.isFinite(v) || t > now + 0.005) {
        invalid = true;
        continue;
      }
      if (t <= lastTimestamp) continue; // Frames already consumed or collected before this trial.
      samples.addLast(new Sample(t, v));
      lastTimestamp = t;
      while (samples.size() > 1 && samples.peekFirst().time() < t - config.windowSeconds()) {
        samples.removeFirst();
      }
      if (samples.size() > 8192) {
        invalid = true;
        samples.removeFirst();
      }
    }
  }

  boolean invalidOrStale(double now) {
    return invalid || now - lastTimestamp > config.maxSignalAgeSeconds();
  }

  Statistics statistics() {
    if (samples.size() < 2) return null;
    double span = samples.peekLast().time() - samples.peekFirst().time();
    double rate = (samples.size() - 1) / span;
    if (span < config.windowSeconds() * 0.95 || rate < config.minSampleRateHz()) return null;
    double sum = 0, timeSum = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
    double origin = samples.peekFirst().time();
    double previousTime = origin;
    for (Sample sample : samples) {
      if (sample.time() - previousTime > config.maxSignalAgeSeconds()) return null;
      previousTime = sample.time();
      sum += sample.velocity();
      timeSum += sample.time() - origin;
      min = Math.min(min, sample.velocity());
      max = Math.max(max, sample.velocity());
    }
    double mean = sum / samples.size();
    double meanTime = timeSum / samples.size();
    double covariance = 0, timeVariance = 0;
    for (Sample sample : samples) {
      double t = sample.time() - origin - meanTime;
      covariance += t * (sample.velocity() - mean);
      timeVariance += t * t;
    }
    return new Statistics(mean, max - min, covariance / timeVariance, rate, min, max);
  }

  /**
   * Count alternating visits outside both sides of a band. Each counted crossing must span the
   * entire band; small fluctuations about its center cannot turn an accelerating ramp into an
   * apparent oscillation. Call only after statistics() supplies a valid window.
   */
  int countCrossings(double center, double halfBand) {
    int previousSide = 0, crossings = 0;
    for (Sample sample : samples) {
      int side =
          sample.velocity() > center + halfBand
              ? 1
              : sample.velocity() < center - halfBand ? -1 : 0;
      if (side == 0) continue;
      if (previousSide != 0 && side != previousSide) crossings++;
      previousSide = side;
    }
    return crossings;
  }

  boolean settled(double now, double minWaitSeconds, boolean acceptable) {
    Statistics stats = statistics();
    return confirm(
        now,
        minWaitSeconds,
        acceptable
            && stats != null
            && Math.abs(stats.slope()) <= config.maxSlope()
            && stats.ripple() <= config.rippleLimit(stats.mean()));
  }

  /** Require every raw sample to stay inside the operating readiness band for the full dwell. */
  boolean heldWithinBand(
      double now, double minWaitSeconds, double target, double tolerance, boolean acceptable) {
    Statistics stats = statistics();
    return confirm(
        now,
        minWaitSeconds,
        acceptable
            && stats != null
            && Double.isFinite(target)
            && Double.isFinite(tolerance)
            && tolerance > 0
            && stats.maxError(target) < tolerance);
  }

  private boolean confirm(double now, double minWaitSeconds, boolean acceptable) {
    if (!acceptable || invalidOrStale(now) || now - startedAt < minWaitSeconds) {
      stableSince = Double.NaN;
      return false;
    }
    if (Double.isNaN(stableSince)) stableSince = now;
    return now - stableSince >= config.confirmationSeconds();
  }
}
