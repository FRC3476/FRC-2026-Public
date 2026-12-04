package frc.robot.commands;

import java.util.ArrayList;
import java.util.List;

/**
 * Fits a bounded affine correction from settled proportional feedback across the operating range.
 */
final class FlywheelVoltageFeedforwardRefinement {
  private record Point(double rps, double errorRps, double toleranceRps) {}

  record Gains(double kS, double kV) {}

  private final List<Point> points = new ArrayList<>();

  void reset() {
    points.clear();
  }

  void add(double targetRps, double errorRps, double toleranceRps) {
    if (!Double.isFinite(targetRps)
        || targetRps <= 0
        || !Double.isFinite(errorRps)
        || !Double.isFinite(toleranceRps)
        || toleranceRps <= 0) {
      throw new IllegalArgumentException("Invalid voltage feedforward refinement point");
    }
    points.add(new Point(targetRps, errorRps, toleranceRps));
  }

  boolean withinTolerance() {
    return points.size() >= 2
        && points.stream().allMatch(p -> Math.abs(p.errorRps()) <= p.toleranceRps());
  }

  Gains correct(double kP, double kS, double kV) {
    if (points.size() < 2 || !Double.isFinite(kP) || kP <= 0) {
      throw new IllegalArgumentException("Insufficient voltage feedforward refinement data");
    }
    // Normalize by each point's mean-error allowance so extra high-speed points cannot
    // overwhelm the tighter low-speed requirement. All points use the same probe gains.
    double weightSum = 0, weightedRps = 0, weightedError = 0;
    for (Point point : points) {
      double weight = 1 / (point.toleranceRps() * point.toleranceRps());
      weightSum += weight;
      weightedRps += weight * point.rps();
      weightedError += weight * point.errorRps();
    }
    double meanRps = weightedRps / weightSum;
    double meanError = weightedError / weightSum;
    double covariance = 0, variance = 0;
    for (Point point : points) {
      double weight = 1 / (point.toleranceRps() * point.toleranceRps());
      covariance += weight * (point.rps() - meanRps) * (point.errorRps() - meanError);
      variance += weight * (point.rps() - meanRps) * (point.rps() - meanRps);
    }
    if (!Double.isFinite(variance) || variance <= 0) {
      throw new IllegalArgumentException("Voltage feedforward refinement needs distinct speeds");
    }
    // Transfer half of the settled P correction, then measure the complete range again.
    double correctionKV = 0.5 * kP * covariance / variance;
    return new Gains(kS + 0.5 * kP * meanError - correctionKV * meanRps, kV + correctionKV);
  }
}
