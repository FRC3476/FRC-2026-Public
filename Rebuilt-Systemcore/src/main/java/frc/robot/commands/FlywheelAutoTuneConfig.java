package frc.robot.commands;

import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.shooter.ShooterConstants;
import java.util.List;
import org.wpilib.math.util.Units;

/**
 * Speeds are mechanism rad/s; gain output units are defined by the tuning command. maxCurrentAmps
 * is a budget for the retained torque-current tuner only; voltage tuning uses existing motor
 * limits.
 */
public record FlywheelAutoTuneConfig(
    double minVelocity,
    double maxVelocity,
    double maxCurrentAmps,
    double maxSafeVelocity,
    double minSupplyVoltage,
    double absoluteError,
    double feedforwardErrorFraction,
    double validationErrorFraction,
    double globalTimeoutSeconds,
    int maxAdjustments,
    int maxFeedforwardPasses,
    List<Double> validationVelocities,
    Settling settling,
    Settling voltageCharacterizationSettling,
    Response response) {

  public record Settling(
      double windowSeconds,
      double confirmationSeconds,
      double minWaitSeconds,
      double maxWaitSeconds,
      double maxSlope,
      double maxRipple,
      double minSampleRateHz,
      double maxSignalAgeSeconds,
      double maxRippleFraction) {
    public Settling(
        double windowSeconds,
        double confirmationSeconds,
        double minWaitSeconds,
        double maxWaitSeconds,
        double maxSlope,
        double maxRipple,
        double minSampleRateHz,
        double maxSignalAgeSeconds) {
      this(
          windowSeconds,
          confirmationSeconds,
          minWaitSeconds,
          maxWaitSeconds,
          maxSlope,
          maxRipple,
          minSampleRateHz,
          maxSignalAgeSeconds,
          0);
    }

    public Settling {
      requirePositive(
          windowSeconds,
          confirmationSeconds,
          maxWaitSeconds,
          maxSlope,
          maxRipple,
          minSampleRateHz,
          maxSignalAgeSeconds);
      if (!Double.isFinite(minWaitSeconds)
          || minWaitSeconds < 0
          || !Double.isFinite(maxRippleFraction)
          || maxRippleFraction < 0
          || maxRippleFraction >= 1
          || maxWaitSeconds <= minWaitSeconds + windowSeconds + confirmationSeconds) {
        throw new IllegalArgumentException("Invalid settling time budget");
      }
    }

    public double rippleLimit(double meanVelocity) {
      return Math.max(maxRipple, Math.abs(meanVelocity) * maxRippleFraction);
    }
  }

  /** Unloaded step-response criteria; final ball-recovery validation is performed on hardware. */
  public record Response(
      double initialKP,
      double maximumKP,
      double multiplier,
      double maxResponseSeconds,
      double maxOvershootFraction) {
    public Response {
      requirePositive(initialKP, maximumKP, multiplier, maxResponseSeconds, maxOvershootFraction);
      if (maximumKP < initialKP || multiplier <= 1 || maxOvershootFraction >= 1) {
        throw new IllegalArgumentException("Invalid proportional-gain search bounds");
      }
    }
  }

  public FlywheelAutoTuneConfig {
    requirePositive(
        minVelocity,
        maxVelocity,
        maxCurrentAmps,
        maxSafeVelocity,
        minSupplyVoltage,
        absoluteError,
        feedforwardErrorFraction,
        validationErrorFraction,
        globalTimeoutSeconds);
    validationVelocities = List.copyOf(validationVelocities);
    if (minVelocity >= maxVelocity
        || maxSafeVelocity <= maxVelocity
        || maxAdjustments < 1
        || maxFeedforwardPasses < 2
        || feedforwardErrorFraction >= 1
        || validationErrorFraction >= 1
        || validationVelocities.size() < 2
        || !validationVelocities.contains(minVelocity)
        || !validationVelocities.contains(maxVelocity)
        || response.maxResponseSeconds()
            <= settling.windowSeconds() + settling.confirmationSeconds()
        || maxSafeVelocity <= maxVelocity * (1 + response.maxOvershootFraction())) {
      throw new IllegalArgumentException("Invalid flywheel tuning configuration");
    }
    for (double velocity : validationVelocities) {
      if (!Double.isFinite(velocity) || velocity < minVelocity || velocity > maxVelocity) {
        throw new IllegalArgumentException("Validation setpoint outside tuning range");
      }
    }
  }

  private static void requirePositive(double... values) {
    for (double value : values) {
      if (!Double.isFinite(value) || value <= 0)
        throw new IllegalArgumentException("Expected finite positive value");
    }
  }

  public double tolerance(double target, boolean validation) {
    return Math.max(
        absoluteError,
        Math.abs(target) * (validation ? validationErrorFraction : feedforwardErrorFraction));
  }

  /**
   * Four X44 FOC motors. Targets are flywheel speeds; the configured feedback ratio handles
   * gearing. The 3,200 RPM target is deliberately conservative.
   */
  public static FlywheelAutoTuneConfig forShooter() {
    var base = shooterDefaults(100);
    var settling = base.settling();
    var response = base.response();
    // Measure drift over the same duration as preparation. Allow acceleration plus a
    // complete two-second window and one-second confirmation before grading the step.
    return withRegulation(
        base,
        new Settling(
            2.0,
            1.0,
            settling.minWaitSeconds(),
            settling.maxWaitSeconds(),
            settling.maxSlope(),
            settling.maxRipple(),
            settling.minSampleRateHz(),
            settling.maxSignalAgeSeconds()),
        new Response(
            response.initialKP(),
            response.maximumKP(),
            response.multiplier(),
            6.0,
            response.maxOvershootFraction()));
  }

  private static FlywheelAutoTuneConfig shooterDefaults(double characterizationRippleRPM) {
    return defaults(
        400,
        3200,
        List.of(400.0, 1600.0, 1975.0, 2240.0, 2450.0, 2550.0, 2975.0, 3200.0),
        characterizationRippleRPM,
        50);
  }

  /** Voltage gains are V/(mechanism rev/s), independent of the torque-current search. */
  public static FlywheelAutoTuneConfig forShooterVoltage() {
    // Identify a stationary mean within the mechanism's existing full readiness band.
    // Independent velocity steps and final regulation must still pass their own criteria.
    return voltageResponse(
        shooterDefaults(
            Units.radiansPerSecondToRotationsPerMinute(
                2 * ShooterConstants.velocitySetpointTolerance)));
  }

  /** Scale the feeder's voltage tuning range with its shooting speed, including that setpoint. */
  public static FlywheelAutoTuneConfig forFeederVoltage() {
    double scale = FeederConstants.SPEED_SCALE;
    double lowRPM = 400 * scale;
    double highRPM = 3000 * scale;
    // This linked feeder has greater open-loop ripple than the shooter. Allow its full
    // operational readiness band while identifying a stable mean; do not copy the shooter's
    // 100 RPM peak-to-peak bound. Drift, fit residual, and closed-loop checks remain separate.
    return voltageResponse(
        defaults(
            lowRPM,
            highRPM,
            List.of(lowRPM, 1500 * scale, 2250 * scale, FeederConstants.FEED_RPM, highRPM),
            Units.radiansPerSecondToRotationsPerMinute(
                2 * FeederConstants.velocitySetpointTolerance)));
  }

  private static FlywheelAutoTuneConfig voltageResponse(FlywheelAutoTuneConfig base) {
    return withRegulation(base, base.settling(), new Response(0.02, 0.32, 1.5, 3.0, 0.05));
  }

  private static FlywheelAutoTuneConfig withRegulation(
      FlywheelAutoTuneConfig base, Settling settling, Response response) {
    return new FlywheelAutoTuneConfig(
        base.minVelocity(),
        base.maxVelocity(),
        base.maxCurrentAmps(),
        base.maxSafeVelocity(),
        base.minSupplyVoltage(),
        base.absoluteError(),
        base.feedforwardErrorFraction(),
        base.validationErrorFraction(),
        base.globalTimeoutSeconds(),
        base.maxAdjustments(),
        base.maxFeedforwardPasses(),
        base.validationVelocities(),
        settling,
        base.voltageCharacterizationSettling(),
        response);
  }

  /** Torque-current range includes the feeder's current shooting speed. */
  public static FlywheelAutoTuneConfig forFeeder() {
    double scale = FeederConstants.SPEED_SCALE;
    double lowRPM = 400 * scale;
    double highRPM = 3000 * scale;
    return defaults(
        lowRPM,
        highRPM,
        List.of(lowRPM, 1500 * scale, 2250 * scale, FeederConstants.FEED_RPM, highRPM));
  }

  /** Use the same reachable speed range and acceptance criteria as the assembled shooter. */
  public static FlywheelAutoTuneConfig forShooterSim() {
    return forShooter();
  }

  private static FlywheelAutoTuneConfig defaults(
      double lowRPM, double highRPM, List<Double> pointsRPM) {
    return defaults(lowRPM, highRPM, pointsRPM, 100);
  }

  private static FlywheelAutoTuneConfig defaults(
      double lowRPM, double highRPM, List<Double> pointsRPM, double characterizationRippleRPM) {
    return defaults(lowRPM, highRPM, pointsRPM, characterizationRippleRPM, 20);
  }

  private static FlywheelAutoTuneConfig defaults(
      double lowRPM,
      double highRPM,
      List<Double> pointsRPM,
      double characterizationRippleRPM,
      double regulationRippleRPM) {
    double low = Units.rotationsPerMinuteToRadiansPerSecond(lowRPM);
    double high = Units.rotationsPerMinuteToRadiansPerSecond(highRPM);
    // The first request is the low setpoint. Give it 10 A at rest so the X44 assembly
    // starts moving without spending the feedforward adjustment budget on breakaway.
    double startKP = 10.0 / Units.radiansToRotations(low);
    double maximumKP = 64 * 10.0 / Units.radiansToRotations(high);
    return new FlywheelAutoTuneConfig(
        low,
        high,
        40,
        high * 1.10,
        9.0,
        Units.rotationsPerMinuteToRadiansPerSecond(10),
        0.02,
        0.01,
        1200,
        // The X44 assembly used 12 corrections just to start moving at the low setpoint.
        // Allow further running-friction corrections within the same current/time budgets.
        24,
        10,
        pointsRPM.stream().map(Units::rotationsPerMinuteToRadiansPerSecond).toList(),
        new Settling(
            0.5,
            0.5,
            2.0,
            60.0,
            Units.rotationsPerMinuteToRadiansPerSecond(3),
            Units.rotationsPerMinuteToRadiansPerSecond(regulationRippleRPM),
            200,
            0.1),
        // Voltage identification and torque-current feedforward fitting need a stable mean.
        // Ripple allowance depends on the mechanism; drift and final regulation stay separate.
        new Settling(
            2.0,
            1.0,
            2.0,
            60.0,
            Units.rotationsPerMinuteToRadiansPerSecond(3),
            Units.rotationsPerMinuteToRadiansPerSecond(characterizationRippleRPM),
            200,
            0.1,
            0.05),
        new Response(startKP, maximumKP, 1.5, 3.0, 0.05));
  }
}
