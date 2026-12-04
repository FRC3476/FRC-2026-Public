package frc.robot.commands;

import java.util.ArrayList;
import java.util.List;

/** Fits V = kS + kV * mechanism rev/s using settled, measured voltage/speed pairs. */
final class FlywheelVoltageCharacterization {
  static final double MAX_VOLTS = 12;
  private static final double[] SWEEP_VOLTS = {1, 2, 3, 4};
  private static final double EXTENSION_STEP_VOLTS = 0.25;
  private final List<Point> points = new ArrayList<>();
  private int index;
  private double requiredCoverageRps;
  private double maxCharacterizationVolts = MAX_VOLTS * 0.9;
  private double requestedVolts = SWEEP_VOLTS[0];

  private record Point(double rps, double volts) {}

  record Fit(double kS, double kV, Residuals residuals) {}

  /** Voltage-domain fit diagnostics; closed-loop velocity tests decide candidate acceptance. */
  record Residuals(double maxVolts, double rmsVolts, double voltageRSquared) {}

  void reset() {
    reset(0);
  }

  void reset(double requiredCoverageRps) {
    reset(requiredCoverageRps, MAX_VOLTS);
  }

  void reset(double requiredCoverageRps, double forwardVoltageLimit) {
    if (!Double.isFinite(requiredCoverageRps) || requiredCoverageRps < 0) {
      throw new IllegalArgumentException("Invalid voltage characterization speed coverage");
    }
    if (!Double.isFinite(forwardVoltageLimit)
        || forwardVoltageLimit <= 0
        || forwardVoltageLimit > MAX_VOLTS
        || (requiredCoverageRps > 0 && forwardVoltageLimit * 0.9 < SWEEP_VOLTS[3])) {
      throw new IllegalArgumentException("Insufficient or invalid characterization voltage budget");
    }
    index = 0;
    points.clear();
    this.requiredCoverageRps = requiredCoverageRps;
    maxCharacterizationVolts = forwardVoltageLimit * 0.9;
    requestedVolts = SWEEP_VOLTS[0];
  }

  double requestedVolts() {
    return requestedVolts;
  }

  /** A non-moving point is breakaway evidence, not a running-friction sample. */
  boolean add(double measuredRps, double measuredVolts) {
    if (!Double.isFinite(measuredRps)
        || !Double.isFinite(measuredVolts)
        || measuredVolts <= 0
        || measuredRps < 0) {
      throw new IllegalArgumentException("Invalid voltage characterization sample");
    }
    if (measuredRps >= 2) points.add(new Point(measuredRps, measuredVolts));
    if (++index < SWEEP_VOLTS.length) {
      requestedVolts = SWEEP_VOLTS[index];
      return false;
    }
    if (requiredCoverageRps == 0) return true;
    if (points.size() < 3) throw new IllegalArgumentException("Too few moving voltage samples");
    // Acquire the operating range before fitting. An approximate affine model is a
    // starting point for feedback testing, not a reason to reject a partial sweep.
    if (measuredRps >= requiredCoverageRps) return true;
    if (requestedVolts() >= maxCharacterizationVolts) {
      throw new IllegalArgumentException(
          "Voltage characterization did not cover 90% of the maximum tuning speed within"
              + " the voltage budget");
    }
    requestedVolts = Math.min(requestedVolts() + EXTENSION_STEP_VOLTS, maxCharacterizationVolts);
    return false;
  }

  Fit fit() {
    if (points.size() < 3) throw new IllegalArgumentException("Too few moving voltage samples");
    double meanX = points.stream().mapToDouble(Point::rps).average().orElseThrow();
    double meanY = points.stream().mapToDouble(Point::volts).average().orElseThrow();
    double minX = points.stream().mapToDouble(Point::rps).min().orElseThrow();
    double maxX = points.stream().mapToDouble(Point::rps).max().orElseThrow();
    if (maxX - minX < 10)
      throw new IllegalArgumentException("Voltage sweep speed span is below 600 RPM");
    double xx = 0, xy = 0;
    for (Point point : points) {
      xx += Math.pow(point.rps - meanX, 2);
      xy += (point.rps - meanX) * (point.volts - meanY);
    }
    double kV = xy / xx;
    double kS = meanY - kV * meanX;
    if (!Double.isFinite(kV) || kV <= 0 || !Double.isFinite(kS) || kS < -0.1) {
      throw new IllegalArgumentException("Voltage fit has nonphysical kS/kV");
    }
    kS = Math.max(0, kS);
    return new Fit(kS, kV, residuals(kS, kV));
  }

  /** Check physical gains and report their error against the original measured sweep. */
  Residuals residuals(double kS, double kV) {
    if (points.size() < 3) throw new IllegalArgumentException("Too few moving voltage samples");
    if (!Double.isFinite(kS) || kS < 0 || !Double.isFinite(kV) || kV <= 0) {
      throw new IllegalArgumentException("Voltage fit has nonphysical kS/kV");
    }
    double meanVolts = points.stream().mapToDouble(Point::volts).average().orElseThrow();
    double maxResidual = 0, squaredResidual = 0, totalVariance = 0;
    for (Point point : points) {
      double error = point.volts - kS - kV * point.rps;
      maxResidual = Math.max(maxResidual, Math.abs(error));
      squaredResidual += error * error;
      totalVariance += Math.pow(point.volts - meanVolts, 2);
    }
    return new Residuals(
        maxResidual,
        Math.sqrt(squaredResidual / points.size()),
        totalVariance > 0 ? 1 - squaredResidual / totalVariance : Double.NaN);
  }
}
