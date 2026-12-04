package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

class FlywheelVelocityWindowTest {
  private final FlywheelAutoTuneConfig.Settling config =
      new FlywheelAutoTuneConfig.Settling(0.5, 0.2, 0, 3, 0.3, 2, 200, 0.1);

  @Test
  void missingSamplesNeverBecomeZeroVelocityConvergence() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    assertFalse(window.settled(0.05, 0, true));
    assertTrue(window.invalidOrStale(0.11));
  }

  @Test
  void steadyFreshSamplesConvergeUsingActualTime() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    boolean settled = false;
    for (int i = 1; i <= 900; i++) {
      double time = i / 1000.0;
      window.add(new double[] {time}, new double[] {200}, time);
      settled = window.settled(time, 0, true);
    }
    assertTrue(settled);
    assertEquals(200, window.statistics().mean(), 1e-9);
  }

  @Test
  void steadyAccelerationIsNotSettlingEvenWhenRippleIsSmall() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 2000; i++) {
      double time = i / 1000.0;
      window.add(new double[] {time}, new double[] {100 + 2 * time}, time);
      assertFalse(window.settled(time, 0, true));
    }
    assertEquals(2, window.statistics().slope(), 1e-8);
    assertTrue(window.statistics().ripple() < config.maxRipple());
  }

  @Test
  void highFrequencyOscillationIsVisibleAndDoesNotConverge() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 2000; i++) {
      double t = i / 1000.0;
      window.add(new double[] {t}, new double[] {200 + 10 * Math.sin(2 * Math.PI * 50 * t)}, t);
      assertFalse(window.settled(t, 0, true));
    }
    assertTrue(window.statistics().ripple() > 19);
    assertTrue(window.countCrossings(window.statistics().mean(), 5) > 20);
  }

  @Test
  void recordedAccelerationIsNotOscillationDespiteRepeatedRawMeanCrossings() throws Exception {
    var settling = FlywheelAutoTuneConfig.forShooterVoltage().settling();
    var up = new FlywheelVelocityWindow(settling);
    var down = new FlywheelVelocityWindow(settling);
    up.reset(0);
    down.reset(0);
    var samples = new java.util.ArrayList<double[]>();
    double rpmToRadiansPerSecond = 2 * Math.PI / 60;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-step-up.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double rpm = Double.parseDouble(fields[1]);
        samples.add(new double[] {time, rpm});
        up.add(new double[] {time}, new double[] {rpm * rpmToRadiansPerSecond}, time);
        down.add(new double[] {time}, new double[] {(3600 - rpm) * rpmToRadiansPerSecond}, time);
        if (up.statistics() != null) {
          assertTrue(up.countCrossings(up.statistics().mean(), 80 * rpmToRadiansPerSecond) <= 1);
          assertTrue(
              down.countCrossings(down.statistics().mean(), 80 * rpmToRadiansPerSecond) <= 1);
        }
      }
    }
    var stats = up.statistics();
    double meanRPM = stats.mean() / rpmToRadiansPerSecond;
    double lastTime = samples.getLast()[0];
    int previousSign = 0, rawCrossings = 0;
    for (var sample : samples) {
      if (sample[0] < lastTime - 0.5) continue;
      int sign = Double.compare(sample[1], meanRPM);
      if (sign != 0 && previousSign != 0 && sign != previousSign) rawCrossings++;
      if (sign != 0) previousSign = sign;
    }
    // Reproduce every part of the former false-positive condition at the abort frame.
    assertTrue(Math.abs(meanRPM - 3200) < 320);
    assertTrue(stats.ripple() / rpmToRadiansPerSecond > 160);
    assertTrue(rawCrossings >= 4);
    assertTrue(stats.slope() / rpmToRadiansPerSecond > 1400);
    assertEquals(1, up.countCrossings(stats.mean(), 80 * rpmToRadiansPerSecond));
    assertFalse(up.settled(lastTime, 0, true));
  }

  @Test
  void smallRippleCannotSupplyCrossingsForAnEarlierLargeExcursion() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 500; i++) {
      double t = i / 1000.0;
      double velocity = t < 0.15 ? 100 + 100 * t / 0.15 : 200 + Math.sin(2 * Math.PI * 50 * t);
      window.add(new double[] {t}, new double[] {velocity}, t);
    }
    assertTrue(window.statistics().ripple() > 90);
    assertEquals(1, window.countCrossings(window.statistics().mean(), 5));
  }

  @Test
  void fiftyHertzAliasedDataCannotQualifyForTheGainSearch() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 100; i++) {
      double t = i * 0.02;
      window.add(new double[] {t}, new double[] {200}, t);
      assertFalse(window.settled(t, 0, true));
    }
    assertNull(window.statistics());
  }

  @Test
  void duplicateFramesCannotExtendFreshness() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    window.add(new double[] {0.01}, new double[] {200}, 0.01);
    window.add(new double[] {0.01}, new double[] {200}, 0.2);
    assertTrue(window.invalidOrStale(0.2));
  }

  @Test
  void invalidArraysAndNonfiniteSamplesAreRejected() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    window.add(new double[] {0.01}, new double[0], 0.01);
    assertTrue(window.invalidOrStale(0.01));
    window.reset(0);
    window.add(new double[] {0.01}, new double[] {Double.NaN}, 0.01);
    assertTrue(window.invalidOrStale(0.01));
  }

  @Test
  void recordedOneVoltShooterRunQualifiesForCharacterizationButNotClosedLoopRegulation()
      throws Exception {
    var tuning = FlywheelAutoTuneConfig.forShooterVoltage();
    var characterization = new FlywheelVelocityWindow(tuning.voltageCharacterizationSettling());
    var regulation = new FlywheelVelocityWindow(tuning.settling());
    characterization.reset(0);
    regulation.reset(0);
    double firstSettled = Double.NaN;
    double lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-one-volt.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine(); // seconds since the voltage request, raw leader RPM
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        characterization.add(new double[] {time}, new double[] {velocity}, time);
        regulation.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        if (characterization.settled(time, 2, true) && Double.isNaN(firstSettled))
          firstSettled = time;
        assertFalse(regulation.settled(time, 2, true));
      }
    }
    assertTrue(firstSettled > 3 && firstSettled < 6, "First settled at " + firstSettled);
    assertEquals(250, characterization.statistics().rateHz(), 3);
  }

  @Test
  void longerCharacterizationWindowStillRejectsDriftAndExcessiveRipple() {
    var settling = FlywheelAutoTuneConfig.forShooterVoltage().voltageCharacterizationSettling();
    var drift = new FlywheelVelocityWindow(settling);
    var ripple = new FlywheelVelocityWindow(settling);
    drift.reset(0);
    ripple.reset(0);
    for (int i = 1; i <= 2000; i++) {
      double t = i * 0.004;
      drift.add(new double[] {t}, new double[] {(325 + 5 * t) * 2 * Math.PI / 60}, t);
      ripple.add(
          new double[] {t},
          new double[] {
            325 * 2 * Math.PI / 60 + 0.55 * settling.maxRipple() * Math.sin(2 * Math.PI * 7 * t)
          },
          t);
      assertFalse(drift.settled(t, 2, true));
      assertFalse(ripple.settled(t, 2, true));
    }
  }

  @Test
  void recordedFourVoltPlateauNeedsSpeedRelativeCharacterizationRipple() throws Exception {
    var c = formerShooterCharacterization();
    var relative = new FlywheelVelocityWindow(c);
    var fixed =
        new FlywheelVelocityWindow(
            new FlywheelAutoTuneConfig.Settling(
                c.windowSeconds(),
                c.confirmationSeconds(),
                c.minWaitSeconds(),
                c.maxWaitSeconds(),
                c.maxSlope(),
                c.maxRipple(),
                c.minSampleRateHz(),
                c.maxSignalAgeSeconds()));
    relative.reset(0);
    fixed.reset(0);
    double firstSettled = Double.NaN;
    double lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-four-volts.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        relative.add(new double[] {time}, new double[] {velocity}, time);
        fixed.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        if (relative.settled(time, 2, true) && Double.isNaN(firstSettled)) firstSettled = time;
        assertFalse(fixed.settled(time, 2, true));
      }
    }
    assertTrue(firstSettled > 10 && firstSettled < 14, "First settled at " + firstSettled);
  }

  private static FlywheelAutoTuneConfig.Settling formerShooterCharacterization() {
    var c = FlywheelAutoTuneConfig.forShooterVoltage().voltageCharacterizationSettling();
    return new FlywheelAutoTuneConfig.Settling(
        c.windowSeconds(),
        c.confirmationSeconds(),
        c.minWaitSeconds(),
        c.maxWaitSeconds(),
        c.maxSlope(),
        100 * 2 * Math.PI / 60,
        c.minSampleRateHz(),
        c.maxSignalAgeSeconds(),
        0.05);
  }

  @Test
  void recordedFocPlateauQualifiesForCharacterizationWithinExistingShooterReadiness()
      throws Exception {
    var c = FlywheelAutoTuneConfig.forShooterVoltage();
    var characterization = new FlywheelVelocityWindow(c.voltageCharacterizationSettling());
    var former = new FlywheelVelocityWindow(formerShooterCharacterization());
    var regulation = new FlywheelVelocityWindow(c.settling());
    characterization.reset(0);
    former.reset(0);
    regulation.reset(0);
    double firstSettled = Double.NaN, lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-foc-four-volts-2026-10-04.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        characterization.add(new double[] {time}, new double[] {velocity}, time);
        former.add(new double[] {time}, new double[] {velocity}, time);
        regulation.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        if (characterization.settled(
                time, c.voltageCharacterizationSettling().minWaitSeconds(), true)
            && Double.isNaN(firstSettled)) firstSettled = time;
        assertFalse(former.settled(time, 2, true));
        assertFalse(regulation.settled(time, 2, true));
      }
    }
    assertTrue(firstSettled > 4 && firstSettled < 8, "First settled at " + firstSettled);
    var stats = characterization.statistics();
    assertEquals(250, stats.rateHz(), 3);
    assertTrue(stats.ripple() > formerShooterCharacterization().rippleLimit(stats.mean()));
    assertTrue(stats.maxError(stats.mean()) < 10, "Raw samples stay within ±10 rad/s readiness");
  }

  @Test
  void recordedInitialSpeedIsAStableMeanButDoesNotYetMeetFinalRegulation() throws Exception {
    var c = FlywheelAutoTuneConfig.forShooterVoltage();
    var preparation = new FlywheelVelocityWindow(c.voltageCharacterizationSettling());
    var regulation = new FlywheelVelocityWindow(c.settling());
    preparation.reset(0);
    regulation.reset(0);
    double firstSettled = Double.NaN;
    double lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-initial-speed.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        preparation.add(new double[] {time}, new double[] {velocity}, time);
        regulation.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        if (preparation.settled(time, 2, true) && Double.isNaN(firstSettled)) firstSettled = time;
        assertFalse(regulation.settled(time, 2, true));
      }
    }
    assertTrue(firstSettled > 3 && firstSettled < 6, "First settled at " + firstSettled);
  }

  @Test
  void recordedStepHoldsReadinessAndMeanAccuracyWithoutMeetingTheFormerRippleGate()
      throws Exception {
    var c = FlywheelAutoTuneConfig.forShooterVoltage();
    var band = new FlywheelVelocityWindow(c.settling());
    var former = new FlywheelVelocityWindow(c.settling());
    band.reset(0);
    former.reset(0);
    double target = 3200 * 2 * Math.PI / 60;
    double firstAccepted = Double.NaN, lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/shooter-step-response.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        band.add(new double[] {time}, new double[] {velocity}, time);
        former.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        var stats = band.statistics();
        boolean meanAccurate =
            stats != null && Math.abs(stats.mean() - target) <= c.tolerance(target, true);
        if (band.heldWithinBand(time, 0, target, 10, meanAccurate) && Double.isNaN(firstAccepted))
          firstAccepted = time;
        assertFalse(former.settled(time, 0, meanAccurate));
      }
    }
    assertTrue(firstAccepted > 1 && firstAccepted < 3, "First accepted at " + firstAccepted);
    assertTrue(band.statistics().maxError(target) < 10);
  }

  @Test
  void oneOutOfBandSampleResetsConfirmationDespiteAnAccurateMean() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 1500; i++) {
      double time = i / 1000.0;
      window.add(new double[] {time}, new double[] {i == 800 ? 211 : 200}, time);
      boolean held = window.heldWithinBand(time, 0, 200, 10, true);
      if (i >= 800 && i < 1490) assertFalse(held, "Accepted at " + time);
    }
    assertTrue(window.heldWithinBand(1.502, 0, 200, 10, true));
    assertFalse(window.heldWithinBand(1.61, 0, 200, 10, true)); // Stale data cannot qualify.
  }

  @Test
  void aFlatSpeedStillNeedsMeanAccuracyAndAdequateSampleRate() {
    var window = new FlywheelVelocityWindow(config);
    window.reset(0);
    for (int i = 1; i <= 1000; i++) {
      double time = i / 1000.0;
      window.add(new double[] {time}, new double[] {205}, time);
      assertFalse(window.heldWithinBand(time, 0, 200, 10, false));
    }
    window.reset(0);
    for (int i = 1; i <= 100; i++) {
      double time = i * 0.02;
      window.add(new double[] {time}, new double[] {200}, time);
      assertFalse(window.heldWithinBand(time, 0, 200, 10, true));
    }
  }

  @Test
  void recordedFeederPlateauUsesItsOwnCharacterizationAllowance() throws Exception {
    var feederConfig = FlywheelAutoTuneConfig.forFeederVoltage().voltageCharacterizationSettling();
    var feeder = new FlywheelVelocityWindow(feederConfig);
    var former = new FlywheelVelocityWindow(formerShooterCharacterization());
    feeder.reset(0);
    former.reset(0);
    double firstAccepted = Double.NaN, lastCheck = 0;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-two-volts.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        double time = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        feeder.add(new double[] {time}, new double[] {velocity}, time);
        former.add(new double[] {time}, new double[] {velocity}, time);
        if (time - lastCheck < 0.02) continue;
        lastCheck = time;
        if (feeder.settled(time, feederConfig.minWaitSeconds(), true)
            && Double.isNaN(firstAccepted)) firstAccepted = time;
        assertFalse(former.settled(time, feederConfig.minWaitSeconds(), true));
      }
    }
    assertTrue(firstAccepted >= 3 && firstAccepted < 10, "First accepted at " + firstAccepted);
    assertEquals(250, feeder.statistics().rateHz(), 3);
  }

  @Test
  void recordedFeederIntermediatePointRemainsInBandButMissesTheMeanAccuracyLimit()
      throws Exception {
    var c = FlywheelAutoTuneConfig.forFeederVoltage();
    var window = new FlywheelVelocityWindow(c.settling());
    window.reset(0);
    double target = 1500 * 2 * Math.PI / 60;
    double lastTime = 0;
    boolean held = false;
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-intermediate-bias-2026-09-30.csv"),
                StandardCharsets.UTF_8))) {
      reader.readLine();
      for (String line; (line = reader.readLine()) != null; ) {
        String[] fields = line.split(",");
        lastTime = Double.parseDouble(fields[0]);
        double velocity = Double.parseDouble(fields[1]) * 2 * Math.PI / 60;
        window.add(new double[] {lastTime}, new double[] {velocity}, lastTime);
        held = window.heldWithinBand(lastTime, c.settling().minWaitSeconds(), target, 20, true);
      }
    }
    assertTrue(held);
    var stats = window.statistics();
    double errorRPM = (target - stats.mean()) * 60 / (2 * Math.PI);
    assertTrue(errorRPM > 15 && errorRPM < 16, "Mean error: " + errorRPM);
    assertTrue(stats.maxError(target) < 20);
    assertEquals(250, stats.rateHz(), 3);
    assertFalse(
        window.heldWithinBand(
            lastTime,
            c.settling().minWaitSeconds(),
            target,
            20,
            Math.abs(stats.mean() - target) <= c.tolerance(target, true)));
  }

  @Test
  void feederCharacterizationStillRejectsDriftAndVariationBeyondItsOwnBound() {
    var c = FlywheelAutoTuneConfig.forFeederVoltage().voltageCharacterizationSettling();
    var drift = new FlywheelVelocityWindow(c);
    var excessiveRipple = new FlywheelVelocityWindow(c);
    drift.reset(0);
    excessiveRipple.reset(0);
    for (int i = 1; i <= 2000; i++) {
      double t = i * 0.004;
      drift.add(new double[] {t}, new double[] {(777 + 5 * t) * 2 * Math.PI / 60}, t);
      excessiveRipple.add(
          new double[] {t},
          new double[] {(777 + 230 * Math.sin(2 * Math.PI * 7 * t)) * 2 * Math.PI / 60},
          t);
      assertFalse(drift.settled(t, 2, true));
      assertFalse(excessiveRipple.settled(t, 2, true));
    }
  }
}
