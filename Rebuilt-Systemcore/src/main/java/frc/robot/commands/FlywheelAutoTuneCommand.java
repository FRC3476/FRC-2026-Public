package frc.robot.commands;

import frc.lib.subsystems.FlywheelTuningInputs;
import frc.lib.subsystems.FlywheelTuningMode;
import frc.lib.subsystems.real.FlywheelSubsystem;
import java.util.Locale;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.system.Timer;

/**
 * Bounded, unloaded flywheel tuning. The voltage entry point measures a voltage/speed fit;
 * torque-current tuning fits running friction. Both test velocity steps and the operating range.
 * Every exit restores the original settings; a successful run reports candidate gains for operator
 * review.
 */
public class FlywheelAutoTuneCommand extends Command {
  enum Phase {
    WAIT_FOR_STOP,
    VOLTAGE_CHARACTERIZE,
    VOLTAGE_FEEDFORWARD_REFINE,
    FEEDFORWARD_LOW,
    FEEDFORWARD_HIGH,
    KP_PREPARE,
    KP_RETRY_STOP,
    KP_UP,
    KP_DOWN,
    VALIDATE,
    DONE
  }

  private final FlywheelSubsystem<?> subsystem;
  private final FlywheelAutoTuneConfig config;
  private final DoubleSupplier clock;
  private FlywheelOperatingPointWindow operatingPointWindow;
  private FlywheelVelocityWindow window;
  private final String logPrefix;
  private final FlywheelTuningMode mode;
  private final FlywheelVoltageCharacterization voltageFit = new FlywheelVoltageCharacterization();
  private final FlywheelVoltageFeedforwardRefinement voltageRefinement =
      new FlywheelVoltageFeedforwardRefinement();
  private Phase phase = Phase.DONE;
  private double startedAt, trialStartedAt, target, initialVelocity;
  private double kS, kV, kP, cycleKS, cycleKV;
  private double regulationTolerance;
  private double forwardVoltageBudget;
  private int adjustments, feedforwardPasses, validationIndex;
  private int refinementIndex, refinementConfirmations;
  private boolean validationPassed, successful;
  private String failure = "";
  private String operatingPointRejection = "";

  public FlywheelAutoTuneCommand(FlywheelSubsystem<?> subsystem, FlywheelAutoTuneConfig config) {
    this(subsystem, config, Timer::getMonotonicTimestamp);
  }

  FlywheelAutoTuneCommand(
      FlywheelSubsystem<?> subsystem, FlywheelAutoTuneConfig config, DoubleSupplier clock) {
    this(subsystem, config, clock, FlywheelTuningMode.TORQUE_CURRENT);
  }

  protected FlywheelAutoTuneCommand(
      FlywheelSubsystem<?> subsystem,
      FlywheelAutoTuneConfig config,
      DoubleSupplier clock,
      FlywheelTuningMode mode) {
    this.subsystem = subsystem;
    this.config = config;
    this.clock = clock;
    this.mode = mode;
    window = new FlywheelVelocityWindow(config.settling());
    operatingPointWindow =
        new FlywheelOperatingPointWindow(config.voltageCharacterizationSettling());
    logPrefix = "AutoTune/" + subsystem.getName() + "/";
    addRequirements(subsystem);
  }

  @Override
  public void initialize() {
    startedAt = clock.getAsDouble();
    kS = kV = cycleKS = cycleKV = 0;
    kP = config.response().initialKP();
    adjustments = feedforwardPasses = validationIndex = 0;
    refinementIndex = refinementConfirmations = 0;
    voltageRefinement.reset();
    validationPassed = successful = false;
    failure = "";
    voltageFit.reset();
    forwardVoltageBudget = Double.NaN;
    Logger.recordOutput(logPrefix + "Mode", mode.name());
    Logger.recordOutput(logPrefix + "FOCEnabled", mode.enableFOC);
    Logger.recordOutput(logPrefix + "Result/OutputUnit", mode.outputUnit);
    Logger.recordOutput(logPrefix + "Result/FOCEnabled", mode.enableFOC);
    Logger.recordOutput(logPrefix + "Result/Success", false);
    Logger.recordOutput(logPrefix + "Result/Restored", false);
    Logger.recordOutput(logPrefix + "Result/ValidationPassed", false);
    Logger.recordOutput(logPrefix + "Result/Failure", "");
    Logger.recordOutput(logPrefix + "Search/RetryReason", "");
    Logger.recordOutput(logPrefix + "VoltageFit/LeastSquaresKS", Double.NaN);
    Logger.recordOutput(logPrefix + "VoltageFit/LeastSquaresKV", Double.NaN);
    Logger.recordOutput(logPrefix + "VoltageFit/MaxResidualVolts", Double.NaN);
    Logger.recordOutput(logPrefix + "VoltageFit/RMSResidualVolts", Double.NaN);
    Logger.recordOutput(logPrefix + "VoltageFit/VoltageRSquared", Double.NaN);
    Logger.recordOutput(logPrefix + "VoltageFit/RefinedMaxResidualVolts", Double.NaN);
    Logger.recordOutput(logPrefix + "Feedforward/Passes", 0);
    Logger.recordOutput(logPrefix + "Feedforward/Confirmations", 0);
    Logger.recordOutput(
        logPrefix + "VoltageFit/RequiredCoverageRPM",
        0.9 * config.maxVelocity() * 60 / (2 * Math.PI));
    // A previous current-mode result must not appear as a candidate with the new voltage unit.
    Logger.recordOutput(logPrefix + "Result/kP", Double.NaN);
    Logger.recordOutput(logPrefix + "Result/kS", Double.NaN);
    Logger.recordOutput(logPrefix + "Result/kV", Double.NaN);
    Logger.recordOutput(logPrefix + "Result/VelocityFilterTimeConstantSeconds", Double.NaN);
    Logger.recordOutput(logPrefix + "TargetVelocity", 0.0);
    boolean currentTuner = mode == FlywheelTuningMode.TORQUE_CURRENT;
    Logger.recordOutput(logPrefix + "Limits/TunerCurrentCapEnabled", currentTuner);
    Logger.recordOutput(
        logPrefix + "Limits/RequestedStatorAmps",
        currentTuner ? config.maxCurrentAmps() : Double.NaN);
    regulationTolerance = subsystem.getVelocitySetpointTolerance();
    if (!currentTuner && (!Double.isFinite(regulationTolerance) || regulationTolerance <= 0)) {
      abort("Invalid configured velocity readiness tolerance");
      return;
    }
    if (!subsystem.beginTuning(
        mode,
        currentTuner ? config.maxCurrentAmps() : Double.NaN,
        FlywheelVoltageCharacterization.MAX_VOLTS)) {
      abort(subsystem.getTuningSetupFailure());
      return;
    }
    enter(Phase.WAIT_FOR_STOP);
  }

  @Override
  public void execute() {
    if (phase == Phase.DONE) return;
    double now = clock.getAsDouble();
    Logger.recordOutput(logPrefix + "ElapsedSeconds", now - startedAt);
    if (!Double.isFinite(now)
        || now < startedAt
        || now - startedAt > config.globalTimeoutSeconds()) {
      abort("Global timeout or invalid clock");
      return;
    }
    String healthFailure = checkMeasurements();
    if (!healthFailure.isEmpty()) {
      abort(healthFailure);
      return;
    }
    var leader = subsystem.getTuningInputs()[0];
    if (mode.isVoltage()) {
      operatingPointWindow.add(now, subsystem.getTuningInputs());
    }
    window.add(leader.timestamps, leader.velocities, now);
    if (window.invalidOrStale(now)) {
      abort("Missing, stale, or invalid velocity samples");
      return;
    }
    var stats = window.statistics();
    Logger.recordOutput(logPrefix + "Window/Valid", stats != null);
    if (stats != null) {
      Logger.recordOutput(logPrefix + "Window/Mean", stats.mean());
      Logger.recordOutput(logPrefix + "Window/Ripple", stats.ripple());
      Logger.recordOutput(logPrefix + "Window/Slope", stats.slope());
      Logger.recordOutput(logPrefix + "Window/RateHz", stats.rateHz());
      Logger.recordOutput(logPrefix + "Window/MeanRPM", stats.mean() * 60 / (2 * Math.PI));
      Logger.recordOutput(logPrefix + "Window/RippleRPM", stats.ripple() * 60 / (2 * Math.PI));
      Logger.recordOutput(
          logPrefix + "Window/SlopeRPMPerSecond", stats.slope() * 60 / (2 * Math.PI));
      Logger.recordOutput(
          logPrefix + "Window/MaxSampleErrorRPM", stats.maxError(target) * 60 / (2 * Math.PI));
      Logger.recordOutput(
          logPrefix + "Window/MeanErrorRPM", Math.abs(stats.mean() - target) * 60 / (2 * Math.PI));
      var settling = settlingForPhase();
      Logger.recordOutput(
          logPrefix + "Window/MaxRippleRPM",
          usesReadinessBand()
              ? Double.NaN
              : settling.rippleLimit(stats.mean()) * 60 / (2 * Math.PI));
    }
    switch (phase) {
      case WAIT_FOR_STOP, KP_RETRY_STOP -> waitForStop(now, stats);
      case VOLTAGE_CHARACTERIZE -> characterizeVoltage(now, stats);
      case VOLTAGE_FEEDFORWARD_REFINE -> refineVoltageFeedforward(now, stats);
      case FEEDFORWARD_LOW, FEEDFORWARD_HIGH -> tuneFeedforward(now, stats);
      case KP_PREPARE -> prepareStep(now, stats);
      case KP_UP, KP_DOWN -> testStep(now, stats);
      case VALIDATE -> validate(now, stats);
      case DONE -> {}
    }
  }

  private String checkMeasurements() {
    FlywheelTuningInputs[] motors = subsystem.getTuningInputs();
    for (int i = 0; i < motors.length; i++) {
      var input = motors[i];
      if (mode == FlywheelTuningMode.VOLTAGE_FOC
          && (!input.proLicenseVerified || !input.proLicensed || input.unlicensedFeatureInUse)) {
        return "Motor "
            + i
            + " Phoenix Pro license unavailable or unlicensed feature during FOC tuning";
      }
      if (!input.connected
          || input.sampleOverflow
          || !Double.isFinite(input.signalAgeSeconds)
          || input.signalAgeSeconds < 0
          || input.signalAgeSeconds > config.settling().maxSignalAgeSeconds()) {
        return "Motor " + i + " telemetry unavailable, stale, reset, or overflowed";
      }
      if (!Double.isFinite(input.velocity)
          || !Double.isFinite(input.torqueCurrentAmps)
          || !Double.isFinite(input.statorCurrentAmps)
          || !Double.isFinite(input.supplyCurrentAmps)
          || !Double.isFinite(input.supplyVoltage)
          || !Double.isFinite(input.motorVoltage))
        return "Motor " + i + " has non-finite telemetry";
      if (input.supplyVoltage < config.minSupplyVoltage())
        return String.format(
            Locale.ROOT,
            "Motor %d supply voltage below tuning minimum during %s: %.2f V < %.2f V",
            i,
            phase,
            input.supplyVoltage,
            config.minSupplyVoltage());
      if (Math.abs(input.velocity) > config.maxSafeVelocity())
        return String.format(
            Locale.ROOT,
            "Motor %d exceeded tuning speed limit during %s: %.1f RPM, limit %.1f RPM",
            i,
            phase,
            input.velocity * 60 / (2 * Math.PI),
            config.maxSafeVelocity() * 60 / (2 * Math.PI));
      if (mode.isVoltage()
          && Math.abs(input.motorVoltage)
              > Math.min(input.voltageLimitVolts, FlywheelVoltageCharacterization.MAX_VOLTS) + 0.25)
        return "Motor " + i + " exceeded tuning voltage limit";
      for (double velocity : input.velocities) {
        if (!Double.isFinite(velocity) || Math.abs(velocity) > config.maxSafeVelocity())
          return "Velocity sample exceeded tuning speed limit or is invalid";
      }
    }
    if (phase != Phase.WAIT_FOR_STOP
        && phase != Phase.KP_RETRY_STOP
        && motors[0].velocity < -config.absoluteError())
      return "Leader moved opposite the commanded direction";
    return "";
  }

  private void waitForStop(double now, FlywheelVelocityWindow.Statistics stats) {
    if (trialTimedOut(now, config.settling().maxWaitSeconds())) {
      abort("Flywheel did not stop with valid high-rate measurements");
      return;
    }
    boolean stationary = stats != null && Math.abs(stats.mean()) <= 0.5;
    if (window.settled(now, config.settling().minWaitSeconds(), stationary)) {
      if (phase == Phase.KP_RETRY_STOP && !subsystem.resumeTuningFollowers()) {
        abort("Could not restore followers before proportional-gain retry");
        return;
      }
      enter(
          phase == Phase.KP_RETRY_STOP
              ? Phase.KP_PREPARE
              : mode.isVoltage() ? Phase.VOLTAGE_CHARACTERIZE : Phase.FEEDFORWARD_LOW);
    }
  }

  private void characterizeVoltage(double now, FlywheelVelocityWindow.Statistics stats) {
    var settling = config.voltageCharacterizationSettling();
    if (trialTimedOut(now, settling.maxWaitSeconds())) {
      String detail =
          stats == null
              ? "no complete high-rate window"
              : String.format(
                  Locale.ROOT,
                  "mean=%.1f RPM, ripple=%.1f/%.1f RPM, drift=%.1f/%.1f RPM/s, rate=%.1f Hz",
                  stats.mean() * 60 / (2 * Math.PI),
                  stats.ripple() * 60 / (2 * Math.PI),
                  settling.rippleLimit(stats.mean()) * 60 / (2 * Math.PI),
                  stats.slope() * 60 / (2 * Math.PI),
                  settling.maxSlope() * 60 / (2 * Math.PI),
                  stats.rateHz());
      abort(
          "Voltage characterization point did not settle at "
              + voltageFit.requestedVolts()
              + " V: "
              + detail);
      return;
    }
    var averages = operatingPointWindow.averages();
    Logger.recordOutput(logPrefix + "OperatingPoint/Valid", averages != null);
    if (!window.settled(now, settling.minWaitSeconds(), averages != null)) return;
    if (!acceptOperatingPoint(averages)) return;
    double measuredVolts = Math.abs(averages[0].voltage());
    if (Math.abs(measuredVolts - voltageFit.requestedVolts()) > 0.25) {
      abort("Measured voltage does not match characterization request");
      return;
    }
    Logger.recordOutput(logPrefix + "VoltageFit/MeasuredVolts", measuredVolts);
    Logger.recordOutput(
        logPrefix + "VoltageFit/MeasuredRPS", stats.mean() / subsystem.getUnitToRotorRatio());
    try {
      if (voltageFit.add(stats.mean() / subsystem.getUnitToRotorRatio(), measuredVolts)) {
        var fit = voltageFit.fit();
        kS = fit.kS();
        kV = fit.kV();
        Logger.recordOutput(logPrefix + "VoltageFit/LeastSquaresKS", kS);
        Logger.recordOutput(logPrefix + "VoltageFit/LeastSquaresKV", kV);
        Logger.recordOutput(logPrefix + "VoltageFit/MaxResidualVolts", fit.residuals().maxVolts());
        Logger.recordOutput(logPrefix + "VoltageFit/RMSResidualVolts", fit.residuals().rmsVolts());
        Logger.recordOutput(
            logPrefix + "VoltageFit/VoltageRSquared", fit.residuals().voltageRSquared());
        Logger.recordOutput(
            logPrefix + "VoltageFit/RefinedMaxResidualVolts", fit.residuals().maxVolts());
        double feedforward = kS + kV * config.maxVelocity() / subsystem.getUnitToRotorRatio();
        if (feedforward >= forwardVoltageBudget * 0.9) {
          abort("Voltage feedforward leaves insufficient headroom at maximum speed");
          return;
        }
        // Refine over every operating speed before the P search. Endpoint-only correction
        // can improve low-speed accuracy while leaving an intermediate model bias.
        // This bounded probe gain is not accepted; full dynamic/final checks follow.
        kP = config.response().maximumKP();
        Logger.recordOutput(logPrefix + "Feedforward/ProbeKP", kP);
        enter(Phase.VOLTAGE_FEEDFORWARD_REFINE);
      } else {
        commandCharacterizationVoltage();
      }
    } catch (IllegalArgumentException error) {
      abort(error.getMessage());
    }
  }

  private void commandCharacterizationVoltage() {
    target = 0;
    if (!subsystem.commandTuningVoltage(voltageFit.requestedVolts())) {
      abort("Motor rejected characterization voltage request");
      return;
    }
    Logger.recordOutput(logPrefix + "VoltageFit/RequestedVolts", voltageFit.requestedVolts());
    resetWindow();
  }

  private void refineVoltageFeedforward(double now, FlywheelVelocityWindow.Statistics stats) {
    var settling = settlingForPhase();
    if (trialTimedOut(now, settling.maxWaitSeconds())) {
      abort(
          "Voltage feedforward refinement point did not settle" + regulationFailureDetails(stats));
      return;
    }
    if (!window.settled(now, settling.minWaitSeconds(), true) || !acceptOperatingPoint()) return;
    double ratio = subsystem.getUnitToRotorRatio();
    double error = target - stats.mean();
    double tolerance = config.tolerance(target, true);
    Logger.recordOutput(logPrefix + "Feedforward/Error", error);
    String pointPrefix = logPrefix + "Feedforward/Point" + refinementIndex + "/";
    Logger.recordOutput(pointPrefix + "TargetRPM", target * 60 / (2 * Math.PI));
    Logger.recordOutput(pointPrefix + "MeanErrorRPM", error * 60 / (2 * Math.PI));
    Logger.recordOutput(pointPrefix + "MeanErrorLimitRPM", tolerance * 60 / (2 * Math.PI));
    voltageRefinement.add(target / ratio, error / ratio, tolerance / ratio);
    if (++refinementIndex < config.validationVelocities().size()) {
      applyAndCommand(config.validationVelocities().get(refinementIndex));
      return;
    }
    feedforwardPasses++;
    Logger.recordOutput(logPrefix + "Feedforward/Passes", feedforwardPasses);
    if (voltageRefinement.withinTolerance()) {
      // Two independent complete passes with unchanged gains precede the P search.
      refinementConfirmations++;
      Logger.recordOutput(logPrefix + "Feedforward/Confirmations", refinementConfirmations);
      if (refinementConfirmations >= 2) {
        kP = config.response().initialKP();
        enter(Phase.KP_PREPARE);
        return;
      }
    } else {
      refinementConfirmations = 0;
      Logger.recordOutput(logPrefix + "Feedforward/Confirmations", 0);
      try {
        var gains = voltageRefinement.correct(kP, kS, kV);
        var residuals = voltageFit.residuals(gains.kS(), gains.kV());
        if (gains.kS() + gains.kV() * config.maxVelocity() / ratio >= forwardVoltageBudget * 0.9) {
          abort("Refined voltage feedforward leaves insufficient headroom at maximum speed");
          return;
        }
        kS = gains.kS();
        kV = gains.kV();
        Logger.recordOutput(logPrefix + "VoltageFit/RefinedMaxResidualVolts", residuals.maxVolts());
      } catch (IllegalArgumentException fitFailure) {
        abort(fitFailure.getMessage());
        return;
      }
    }
    if (feedforwardPasses >= config.maxFeedforwardPasses()) {
      abort("Voltage feedforward pass limit reached without accuracy across the operating range");
      return;
    }
    enter(Phase.VOLTAGE_FEEDFORWARD_REFINE);
  }

  private void tuneFeedforward(double now, FlywheelVelocityWindow.Statistics stats) {
    var settling = settlingForPhase();
    if (trialTimedOut(now, settling.maxWaitSeconds())) {
      abort("Feedforward trial did not settle" + settlingFailureDetails(stats));
      return;
    }
    if (!window.settled(now, settling.minWaitSeconds(), true)) {
      return;
    }
    if (!acceptOperatingPoint()) return;
    double error = target - stats.mean();
    Logger.recordOutput(logPrefix + "Feedforward/Error", error);
    if (Math.abs(error) <= config.tolerance(target, false)) {
      if (phase == Phase.FEEDFORWARD_LOW) {
        enter(Phase.FEEDFORWARD_HIGH);
      } else {
        feedforwardPasses++;
        // Both speeds must pass after a full additional cycle without meaningful gain
        // changes.
        boolean unchanged =
            Math.abs(kS - cycleKS) <= Math.max(0.01, Math.abs(cycleKS) * 0.02)
                && Math.abs(kV - cycleKV) <= Math.max(0.0001, Math.abs(cycleKV) * 0.02);
        if (feedforwardPasses >= 2 && unchanged) {
          enter(Phase.KP_PREPARE);
        } else if (feedforwardPasses >= config.maxFeedforwardPasses()) {
          abort("Feedforward pass limit reached without convergence");
        } else {
          cycleKS = kS;
          cycleKV = kV;
          enter(Phase.FEEDFORWARD_LOW);
        }
      }
      return;
    }
    if (++adjustments > config.maxAdjustments()) {
      abort(
          "Feedforward adjustment limit reached without meeting velocity tolerance"
              + settlingFailureDetails(stats));
      return;
    }
    // Transfer half of the settled proportional correction to feedforward. Only valid,
    // unsaturated operating points reach here; no acceleration current enters this estimate.
    if (phase == Phase.FEEDFORWARD_LOW) {
      kS = Math.max(0, kS + 0.5 * kP * error / subsystem.getUnitToRotorRatio());
    } else {
      kV = Math.max(0, kV + 0.5 * kP * error / target);
    }
    if (kS + kV * config.maxVelocity() / subsystem.getUnitToRotorRatio()
        >= config.maxCurrentAmps()) {
      abort("Feedforward estimate consumes the tuning current budget");
      return;
    }
    applyAndCommand(target);
  }

  private void prepareStep(double now, FlywheelVelocityWindow.Statistics stats) {
    var settling = settlingForPhase();
    if (trialTimedOut(now, settling.maxWaitSeconds())) {
      abort(
          "Could not establish initial speed for proportional-gain step test"
              + settlingFailureDetails(stats));
      return;
    }
    if (window.settled(now, settling.minWaitSeconds(), true)) {
      if (!acceptOperatingPoint()) return;
      if (atTarget(stats, true)) enter(Phase.KP_UP);
      else if (mode.isVoltage()) {
        // A least-squares feedforward can have a small residual. Let the bounded P search
        // correct steady error before asking that gain to pass both dynamic steps.
        if (kP >= config.response().maximumKP()) {
          abort("No proportional gain met the initial velocity tolerance within the search bounds");
        } else {
          kP = Math.min(kP * config.response().multiplier(), config.response().maximumKP());
          applyAndCommand(config.minVelocity());
        }
      }
    }
  }

  private void testStep(double now, FlywheelVelocityWindow.Statistics stats) {
    double excursion =
        Math.max(
            config.absoluteError(),
            Math.abs(target - initialVelocity) * config.response().maxOvershootFraction());
    // Voltage regulation already permits raw ripple within the mechanism's readiness band.
    // A step must not abort on a sample that final regulation would accept. Mean target error
    // and the confirmation interval still have to pass independently before accepting a gain.
    if (mode.isVoltage()) excursion = Math.max(excursion, regulationTolerance);
    boolean increasing = target > initialVelocity;
    Logger.recordOutput(logPrefix + "Step/OvershootAllowanceRPM", excursion * 60 / (2 * Math.PI));
    for (double velocity : subsystem.getTuningInputs()[0].velocities) {
      if (increasing ? velocity > target + excursion : velocity < target - excursion) {
        String reason =
            String.format(
                Locale.ROOT,
                "Step overshoot exceeded the response criterion during %s at kP=%.5f:"
                    + " sample=%.1f RPM, target=%.1f RPM, allowance=%.1f RPM; no gain accepted",
                phase,
                kP,
                velocity * 60 / (2 * Math.PI),
                target * 60 / (2 * Math.PI),
                excursion * 60 / (2 * Math.PI));
        if (mode.isVoltage() && kP < config.response().maximumKP()) {
          // A single excursion can result from weak feedback correcting model residual.
          // Reject this trial, stop the group, and test the next bounded P from rest.
          // Health/absolute-speed failures and sustained oscillation still abort the run.
          Logger.recordOutput(logPrefix + "Search/RetryReason", reason);
          kP = Math.min(kP * config.response().multiplier(), config.response().maximumKP());
          enter(Phase.KP_RETRY_STOP);
        } else {
          abort(reason + "; proportional-gain search limit reached");
        }
        return;
      }
    }
    double minimumOscillationSwing =
        Math.max(
            (mode.isVoltage() ? regulationTolerance : config.settling().maxRipple()) * 2,
            Math.abs(target) * 0.05);
    int crossings =
        stats == null ? 0 : window.countCrossings(stats.mean(), minimumOscillationSwing / 2);
    Logger.recordOutput(logPrefix + "Step/OscillationCrossings", crossings);
    Logger.recordOutput(
        logPrefix + "Step/MinimumOscillationSwingRPM",
        minimumOscillationSwing * 60 / (2 * Math.PI));
    if (stats != null && Math.abs(stats.mean() - target) < target * 0.1 && crossings >= 4) {
      abort(
          String.format(
              Locale.ROOT,
              "Oscillation detected during step test %s at kP=%.5f: %d crossings spanning at least"
                  + " %.1f RPM; no gain accepted",
              phase,
              kP,
              crossings,
              minimumOscillationSwing * 60 / (2 * Math.PI)));
      return;
    }
    boolean timedOut = trialTimedOut(now, config.response().maxResponseSeconds());
    if (!timedOut && regulationSettled(now, 0, atTarget(stats, true))) {
      if (!acceptOperatingPoint()) return;
      Logger.recordOutput(
          logPrefix + "Step/" + phase.name() + "/SettlingSeconds", now - trialStartedAt);
      if (phase == Phase.KP_UP) enter(Phase.KP_DOWN);
      else enter(Phase.VALIDATE);
    } else if (timedOut) {
      // A slow response is not proof of oscillation. Increase only within explicit bounds and
      // repeat the full low -> high -> low test. Never accept an untested backoff value.
      Logger.recordOutput(
          logPrefix + "Search/RetryReason",
          String.format(
                  Locale.ROOT,
                  "Step did not confirm settling within %.1f seconds",
                  config.response().maxResponseSeconds())
              + regulationFailureDetails(stats));
      if (kP >= config.response().maximumKP()) {
        abort(
            "No proportional gain met the step-response criterion within the search bounds"
                + regulationFailureDetails(stats));
        return;
      }
      kP = Math.min(kP * config.response().multiplier(), config.response().maximumKP());
      enter(Phase.KP_PREPARE);
    }
  }

  private void validate(double now, FlywheelVelocityWindow.Statistics stats) {
    if (trialTimedOut(now, config.settling().maxWaitSeconds())) {
      abort("Validation point did not settle" + regulationFailureDetails(stats));
      return;
    }
    if (regulationSettled(now, config.settling().minWaitSeconds(), true)) {
      if (!acceptOperatingPoint()) return;
      double error = Math.abs(stats.mean() - target);
      Logger.recordOutput(logPrefix + "Validate/Point" + validationIndex + "/Target", target);
      Logger.recordOutput(logPrefix + "Validate/Point" + validationIndex + "/Error", error);
      if (!atTarget(stats, true)) {
        String reason =
            String.format(
                Locale.ROOT,
                "Validation failed at %.1f RPM%s",
                target * 60 / (2 * Math.PI),
                regulationFailureDetails(stats));
        if (mode.isVoltage() && kP < config.response().maximumKP()) {
          // Passing the endpoint steps does not prove accuracy at intermediate speeds. A
          // bounded P increase can correct model residual there, but must pass both steps
          // and restart validation from its first point before this gain can be accepted.
          Logger.recordOutput(logPrefix + "Search/RetryReason", reason);
          kP = Math.min(kP * config.response().multiplier(), config.response().maximumKP());
          enter(Phase.KP_PREPARE);
        } else {
          abort(
              reason
                  + (mode.isVoltage()
                      ? "; proportional-gain search limit reached; no gain accepted"
                      : ""));
        }
        return;
      }
      validationIndex++;
      if (validationIndex == config.validationVelocities().size()) {
        validationPassed = true;
        phase = Phase.DONE;
        subsystem.stopTuningMotors();
      } else {
        applyAndCommand(config.validationVelocities().get(validationIndex));
      }
    }
  }

  /** Discard operating points where limiting or unequal motor contribution invalidates the fit. */
  private boolean acceptOperatingPoint() {
    if (!mode.isVoltage()) return acceptOperatingPoint(null);
    var averages = operatingPointWindow.averages();
    Logger.recordOutput(logPrefix + "OperatingPoint/Valid", averages != null);
    // Compare measured voltage over a complete window; phase deadlines still apply.
    return averages != null && acceptOperatingPoint(averages);
  }

  private boolean acceptOperatingPoint(FlywheelOperatingPointWindow.Average[] averages) {
    FlywheelTuningInputs[] motors = subsystem.getTuningInputs();
    double leaderVoltage = averages == null ? motors[0].motorVoltage : averages[0].voltage();
    for (int i = 0; i < motors.length; i++) {
      var input = motors[i];
      double velocity = averages == null ? input.velocity : averages[i].velocity();
      double voltage = averages == null ? input.motorVoltage : averages[i].voltage();
      if (averages != null) {
        Logger.recordOutput(
            logPrefix + "OperatingPoint/Motor" + i + "/MeanRPM", velocity * 60 / (2 * Math.PI));
        Logger.recordOutput(logPrefix + "OperatingPoint/Motor" + i + "/MeanVolts", voltage);
        Logger.recordOutput(
            logPrefix + "OperatingPoint/Motor" + i + "/VelocityRateHz",
            averages[i].velocitySampleRateHz());
        if (phase == Phase.VOLTAGE_CHARACTERIZE) {
          Logger.recordOutput(
              logPrefix + "VoltageFit/Motor" + i + "/MeanRPM", velocity * 60 / (2 * Math.PI));
          Logger.recordOutput(logPrefix + "VoltageFit/Motor" + i + "/MeanVolts", voltage);
        }
      }
      double current = mode.isVoltage() ? input.statorCurrentAmps : input.torqueCurrentAmps;
      double limit = mode.isVoltage() ? input.statorLimitAmps : input.torqueLimitAmps;
      if (Math.abs(current) >= limit * 0.95
          || Math.abs(input.supplyCurrentAmps) >= input.supplyLimitAmps * 0.95
          || Math.abs(input.motorVoltage) >= input.supplyVoltage * 0.95
          || (mode.isVoltage() && Math.abs(input.motorVoltage) >= input.voltageLimitVolts * 0.95)) {
        return rejectOperatingPoint(
            String.format(
                Locale.ROOT,
                "Motor %d is saturated at the measurement point during %s %s: %s",
                i,
                phase,
                phase == Phase.VOLTAGE_CHARACTERIZE
                    ? String.format(Locale.ROOT, "at %.2f V request", voltageFit.requestedVolts())
                    : String.format(Locale.ROOT, "at %.1f RPM target", target * 60 / (2 * Math.PI)),
                saturationDetails(input, current, limit)));
      }
      double outputDifference =
          mode.isVoltage()
              ? Math.abs(Math.abs(voltage) - Math.abs(leaderVoltage))
              : Math.abs(Math.abs(input.torqueCurrentAmps) - Math.abs(motors[0].torqueCurrentAmps));
      double outputTolerance =
          mode.isVoltage() ? 0.25 : Math.max(2.0, Math.abs(motors[0].torqueCurrentAmps) * 0.25);
      if (i > 0 && outputDifference > outputTolerance) {
        return rejectOperatingPoint(
            String.format(
                Locale.ROOT,
                "Follower %d %s output disagrees with the leader during %s:"
                    + " output difference=%.3f/%.3f %s",
                i,
                mode.outputUnit,
                phase,
                outputDifference,
                outputTolerance,
                mode.outputUnit));
      }
    }
    operatingPointRejection = "";
    Logger.recordOutput(logPrefix + "OperatingPoint/RejectedReason", "");
    return true;
  }

  private boolean rejectOperatingPoint(String reason) {
    if (mode.isVoltage()) {
      abort(reason);
    } else {
      // A current sample can disqualify this fit point, but cannot abort the run.
      // Persistent limiting or unequal contribution remains bounded by the phase deadline.
      operatingPointRejection = "; last rejected operating point: " + reason;
      Logger.recordOutput(logPrefix + "OperatingPoint/RejectedReason", reason);
    }
    return false;
  }

  private String saturationDetails(FlywheelTuningInputs input, double current, double limit) {
    if (Math.abs(current) >= limit * 0.95) {
      return limitDetails(
          mode.isVoltage() ? "stator current" : "torque current", current, limit, "A");
    }
    if (Math.abs(input.supplyCurrentAmps) >= input.supplyLimitAmps * 0.95) {
      return limitDetails("supply current", input.supplyCurrentAmps, input.supplyLimitAmps, "A");
    }
    if (Math.abs(input.motorVoltage) >= input.supplyVoltage * 0.95) {
      return limitDetails(
          "motor voltage relative to supply", input.motorVoltage, input.supplyVoltage, "V");
    }
    return limitDetails(
        "motor voltage relative to controller limit",
        input.motorVoltage,
        input.voltageLimitVolts,
        "V");
  }

  private static String limitDetails(String quantity, double measured, double limit, String unit) {
    return String.format(
        Locale.ROOT,
        "%s=%.2f %s >= %.2f %s (95%% of %.2f %s limit)",
        quantity,
        Math.abs(measured),
        unit,
        limit * 0.95,
        unit,
        limit,
        unit);
  }

  private boolean atTarget(FlywheelVelocityWindow.Statistics stats, boolean validation) {
    return stats != null && Math.abs(stats.mean() - target) <= config.tolerance(target, validation);
  }

  private boolean usesReadinessBand() {
    return mode.isVoltage()
        && (phase == Phase.KP_UP || phase == Phase.KP_DOWN || phase == Phase.VALIDATE);
  }

  private boolean regulationSettled(double now, double minWaitSeconds, boolean acceptable) {
    return usesReadinessBand()
        ? window.heldWithinBand(now, minWaitSeconds, target, regulationTolerance, acceptable)
        : window.settled(now, minWaitSeconds, acceptable);
  }

  private String regulationFailureDetails(FlywheelVelocityWindow.Statistics stats) {
    if (!mode.isVoltage()) return settlingFailureDetails(stats);
    if (stats == null) return "";
    return String.format(
        Locale.ROOT,
        " during %s at kP=%.5f: mean error=%.1f/%.1f RPM, max sample error=%.1f/%.1f RPM",
        phase,
        kP,
        Math.abs(stats.mean() - target) * 60 / (2 * Math.PI),
        config.tolerance(target, true) * 60 / (2 * Math.PI),
        stats.maxError(target) * 60 / (2 * Math.PI),
        regulationTolerance * 60 / (2 * Math.PI));
  }

  private String settlingFailureDetails(FlywheelVelocityWindow.Statistics stats) {
    String trial =
        String.format(
            Locale.ROOT,
            " during %s at %.1f RPM target, kP=%.5f, kS=%.5f, kV=%.6f:",
            phase,
            target * 60 / (2 * Math.PI),
            kP,
            kS,
            kV);
    if (stats == null) return trial + " no complete high-rate window" + operatingPointRejection;
    var settling = settlingForPhase();
    return trial
        + String.format(
            Locale.ROOT,
            " mean=%.1f RPM, ripple=%.1f/%.1f RPM, drift=%.1f/%.1f RPM/s, rate=%.1f Hz",
            stats.mean() * 60 / (2 * Math.PI),
            stats.ripple() * 60 / (2 * Math.PI),
            settling.rippleLimit(stats.mean()) * 60 / (2 * Math.PI),
            stats.slope() * 60 / (2 * Math.PI),
            settling.maxSlope() * 60 / (2 * Math.PI),
            stats.rateHz())
        + operatingPointRejection;
  }

  private boolean trialTimedOut(double now, double duration) {
    return now - trialStartedAt >= duration;
  }

  private void enter(Phase next) {
    phase = next;
    adjustments = 0;
    Logger.recordOutput(logPrefix + "Phase", phase.name());
    switch (next) {
      case WAIT_FOR_STOP -> resetWindow();
      case KP_RETRY_STOP -> {
        if (!subsystem.stopTuningMotors()) {
          abort("Could not stop all motors after rejecting the proportional-gain trial");
          return;
        }
        target = 0;
        Logger.recordOutput(logPrefix + "TargetVelocity", target);
        resetWindow();
      }
      case VOLTAGE_CHARACTERIZE -> {
        forwardVoltageBudget = FlywheelVoltageCharacterization.MAX_VOLTS;
        for (var motor : subsystem.getTuningInputs()) {
          if (!Double.isFinite(motor.forwardVoltageLimitVolts)
              || motor.forwardVoltageLimitVolts <= 0) {
            abort("Invalid live forward voltage limit for characterization");
            return;
          }
          forwardVoltageBudget = Math.min(forwardVoltageBudget, motor.forwardVoltageLimitVolts);
        }
        Logger.recordOutput(logPrefix + "VoltageFit/ForwardVoltageBudget", forwardVoltageBudget);
        try {
          voltageFit.reset(
              0.9 * config.maxVelocity() / subsystem.getUnitToRotorRatio(), forwardVoltageBudget);
          commandCharacterizationVoltage();
        } catch (IllegalArgumentException error) {
          abort(error.getMessage());
        }
      }
      case VOLTAGE_FEEDFORWARD_REFINE -> {
        refinementIndex = 0;
        voltageRefinement.reset();
        applyAndCommand(config.validationVelocities().get(0));
      }
      case FEEDFORWARD_LOW, KP_PREPARE, KP_DOWN -> applyAndCommand(config.minVelocity());
      case FEEDFORWARD_HIGH, KP_UP -> applyAndCommand(config.maxVelocity());
      case VALIDATE -> {
        validationIndex = 0;
        applyAndCommand(config.validationVelocities().get(0));
      }
      case DONE -> {}
    }
  }

  private void applyAndCommand(double velocity) {
    target = velocity;
    initialVelocity = subsystem.getTuningInputs()[0].velocity;
    if (!subsystem.applyTuningGains(kP, kS, kV) || !subsystem.commandTuningVelocity(velocity)) {
      abort("Motor rejected tuning gains or velocity request");
      return;
    }
    // Config writes can block: start timing only after the request has been accepted.
    resetWindow();
    Logger.recordOutput(logPrefix + "TargetVelocity", target);
    Logger.recordOutput(logPrefix + "Trial/kP", kP);
    Logger.recordOutput(logPrefix + "Trial/kS", kS);
    Logger.recordOutput(logPrefix + "Trial/kV", kV);
  }

  private FlywheelAutoTuneConfig.Settling settlingForPhase() {
    // Identify running friction and establish the initial speed from a stationary mean.
    // The weak current-mode probe must be able to adjust its feedforward before it is
    // required to meet final regulation quality. Steps and validation use their own window.
    return phase == Phase.VOLTAGE_CHARACTERIZE
            || phase == Phase.FEEDFORWARD_LOW
            || phase == Phase.FEEDFORWARD_HIGH
            || phase == Phase.KP_PREPARE
            || phase == Phase.VOLTAGE_FEEDFORWARD_REFINE
        ? config.voltageCharacterizationSettling()
        : config.settling();
  }

  private void resetWindow() {
    trialStartedAt = clock.getAsDouble();
    operatingPointRejection = "";
    Logger.recordOutput(logPrefix + "OperatingPoint/RejectedReason", "");
    var settling = settlingForPhase();
    window = new FlywheelVelocityWindow(settling);
    window.reset(trialStartedAt);
    operatingPointWindow = new FlywheelOperatingPointWindow(settling);
    Logger.recordOutput(logPrefix + "OperatingPoint/Valid", false);
    Logger.recordOutput(
        logPrefix + "Window/Purpose",
        phase == Phase.KP_PREPARE
            ? "INITIAL_CONDITION"
            : phase == Phase.VOLTAGE_CHARACTERIZE
                ? "CHARACTERIZATION"
                : phase == Phase.VOLTAGE_FEEDFORWARD_REFINE
                        || phase == Phase.FEEDFORWARD_LOW
                        || phase == Phase.FEEDFORWARD_HIGH
                    ? "FEEDFORWARD_REFINEMENT"
                    : "REGULATION");
    Logger.recordOutput(logPrefix + "Window/DurationSeconds", settling.windowSeconds());
    Logger.recordOutput(
        logPrefix + "Window/Acceptance",
        usesReadinessBand() ? "READINESS_BAND" : "RIPPLE_AND_SLOPE");
    Logger.recordOutput(
        logPrefix + "Window/SampleErrorLimitRPM",
        usesReadinessBand() ? regulationTolerance * 60 / (2 * Math.PI) : Double.NaN);
    Logger.recordOutput(
        logPrefix + "Window/MeanErrorLimitRPM",
        config.tolerance(target, true) * 60 / (2 * Math.PI));
    Logger.recordOutput(
        logPrefix + "Window/MaxRippleRPM",
        usesReadinessBand() ? Double.NaN : settling.maxRipple() * 60 / (2 * Math.PI));
    Logger.recordOutput(
        logPrefix + "Window/MaxSlopeRPMPerSecond",
        usesReadinessBand() ? Double.NaN : settling.maxSlope() * 60 / (2 * Math.PI));
  }

  private void abort(String reason) {
    failure = reason;
    validationPassed = false;
    phase = Phase.DONE;
    subsystem.stopTuningMotors();
    Logger.recordOutput(logPrefix + "Result/Failure", reason);
  }

  @Override
  public boolean isFinished() {
    return phase == Phase.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) failure = "Interrupted";
    double velocityFilterSeconds = subsystem.getTuningInputs()[0].velocityFilterTimeConstantSeconds;
    boolean restored = subsystem.finishTuning();
    if (!restored)
      failure =
          failure
              + " Configuration restore or neutral/follower request failed; inspect"
              + " motors before reuse";
    successful = validationPassed && !interrupted && restored;
    Logger.recordOutput(logPrefix + "Result/Success", successful);
    Logger.recordOutput(logPrefix + "Result/ValidationPassed", validationPassed);
    Logger.recordOutput(logPrefix + "Result/Restored", restored);
    Logger.recordOutput(logPrefix + "Result/Failure", failure);
    Logger.recordOutput(logPrefix + "Phase", Phase.DONE.name());
    if (successful) {
      Logger.recordOutput(logPrefix + "Result/kP", kP);
      Logger.recordOutput(logPrefix + "Result/kS", kS);
      Logger.recordOutput(logPrefix + "Result/kV", kV);
      Logger.recordOutput(logPrefix + "Result/VelocityFilterTimeConstantSeconds", velocityFilterSeconds);
      System.out.printf(
          "FlywheelAutoTune %s (%s output, FOC=%s, mechanism rev/s): validated candidate"
              + " .withKS(%.5f).withKV(%.6f).withKP(%.5f); kI/kD/kG/kA=0. Original"
              + " settings restored.%n",
          subsystem.getName(), mode.outputUnit, mode.enableFOC, kS, kV, kP);
    } else {
      System.out.println("FlywheelAutoTune " + subsystem.getName() + ": FAILED — " + failure);
    }
  }

  public boolean wasSuccessful() {
    return successful;
  }

  public String getFailureReason() {
    return failure;
  }

  Phase getPhase() {
    return phase;
  }
}
