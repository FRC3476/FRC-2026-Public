package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import org.junit.jupiter.api.Test;

class FlywheelVoltageCharacterizationTest {
  @Test
  void recordedFeederSweepCannotFinishBelowTheOperatingRange() {
    var fit = new FlywheelVoltageCharacterization();
    fit.reset(2700.0 / 60);
    double[] recordedRps = {4.75512109375, 13.918203125, 23.76098973927147, 31.657421875};
    for (int i = 0; i < recordedRps.length; i++) assertFalse(fit.add(recordedRps[i], i + 1));
    assertEquals(4.25, fit.requestedVolts());
  }

  @Test
  void extendedSweepMeasuresNearTheTopOfTheRangeAndRetainsThePhysicalFit() {
    var fit = new FlywheelVoltageCharacterization();
    fit.reset(48);
    double measuredRps;
    boolean complete;
    do {
      double volts = fit.requestedVolts();
      assertTrue(volts <= 7.2);
      measuredRps = (volts - 0.3) / 0.11;
      complete = fit.add(measuredRps, volts);
    } while (!complete);
    assertTrue(measuredRps >= 48);
    assertEquals(0.3, fit.fit().kS(), 1e-8);
    assertEquals(0.11, fit.fit().kV(), 1e-8);
  }

  @Test
  void highSpeedNonlinearityIsReportedInsteadOfVetoingVelocityTesting() {
    var fit = new FlywheelVoltageCharacterization();
    fit.reset(45);
    for (int i = 1; i <= 4; i++) assertFalse(fit.add((i - 0.3) / 0.11, i));
    double volts = fit.requestedVolts();
    assertTrue(fit.add((volts - 0.3) / 0.085, volts));
    assertTrue(fit.fit().residuals().maxVolts() > 0.15);
    assertTrue(fit.fit().residuals().rmsVolts() > 0);
    assertTrue(fit.fit().residuals().voltageRSquared() < 1);
  }

  @Test
  void recordedPartialSweepReportsItsErrorAndContinuesToRequiredSpeed() throws Exception {
    var fit = new FlywheelVoltageCharacterization();
    fit.reset(45);
    try (var reader =
        new BufferedReader(
            new InputStreamReader(
                getClass().getResourceAsStream("/flywheel/feeder-fit-residual-2026-09-30.csv"),
                StandardCharsets.UTF_8))) {
      for (String line : reader.lines().skip(1).toList()) {
        String[] values = line.split(",");
        assertFalse(fit.add(Double.parseDouble(values[1]), Double.parseDouble(values[2])));
      }
    }
    assertEquals(4.5, fit.requestedVolts());
    var partial = fit.fit();
    assertEquals(0.19553605233715388, partial.residuals().maxVolts(), 1e-9);
    assertEquals(0.1170929502061533, partial.residuals().rmsVolts(), 1e-9);
    assertEquals(0.9907949959742981, partial.residuals().voltageRSquared(), 1e-9);
    // The log ended at 4.25 V. Subsequent plateaus here are synthetic, not a
    // claim that the recorded hardware run covered the complete speed range.
    boolean complete;
    double rps;
    do {
      double volts = fit.requestedVolts();
      rps = (volts - 0.6) / 0.097;
      complete = fit.add(rps, volts);
    } while (!complete);
    assertTrue(rps >= 45);
    assertTrue(fit.fit().kV() > 0);
    assertTrue(fit.fit().residuals().maxVolts() > 0.15);
  }

  @Test
  void unreachableCoverageFailsWithinTheVoltageBudget() {
    var fit = new FlywheelVoltageCharacterization();
    fit.reset(45, 8);
    var error =
        assertThrows(
            IllegalArgumentException.class,
            () -> {
              for (int i = 0; i < 30; i++) {
                double volts = fit.requestedVolts();
                assertTrue(volts <= 7.2);
                assertFalse(fit.add((volts - 0.3) / 0.2, volts));
              }
              fail("An unreachable range must terminate");
            });
    assertTrue(error.getMessage().contains("did not cover"));
  }

  @Test
  void reportsApproximationErrorForANonlinearVoltageSpeedRelationship() {
    var fit = new FlywheelVoltageCharacterization();
    fit.add(4, 1);
    fit.add(9, 2);
    fit.add(14, 3);
    fit.add(17, 4);
    assertTrue(fit.fit().residuals().maxVolts() > 0.15);
    // Diagnostics do not authorize nonphysical feedforward refinements.
    assertThrows(IllegalArgumentException.class, () -> fit.residuals(-0.1, 0.2));
    assertThrows(IllegalArgumentException.class, () -> fit.residuals(0.3, 0));
    assertThrows(IllegalArgumentException.class, () -> fit.residuals(Double.NaN, 0.2));
  }

  @Test
  void insufficientSpeedSpanCannotProduceAUsefulFit() {
    var fit = new FlywheelVoltageCharacterization();
    for (int i = 0; i < 4; i++) fit.add(10 + i, 1 + i);
    assertThrows(IllegalArgumentException.class, fit::fit);
  }

  @Test
  void rejectsNegativeVelocitySlopeAndInvalidMeasurements() {
    var fit = new FlywheelVoltageCharacterization();
    for (int i = 0; i < 4; i++) fit.add(40 - i * 10, i + 1);
    assertThrows(IllegalArgumentException.class, fit::fit);
    fit.reset();
    for (int i = 0; i < 4; i++) fit.add(new double[] {5, 10, 15, 18}[i], i + 1);
    assertThrows(IllegalArgumentException.class, fit::fit); // Intercept below -0.1 V.
    fit.reset();
    assertThrows(IllegalArgumentException.class, () -> fit.add(Double.NaN, 2));
  }
}
