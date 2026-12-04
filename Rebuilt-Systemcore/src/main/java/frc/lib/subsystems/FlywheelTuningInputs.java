package frc.lib.subsystems;

import org.littletonrobotics.junction.AutoLog;

/** Timestamped tuning measurements, kept in logged IO for simulation and replay. */
@AutoLog
public class FlywheelTuningInputs {
  public boolean connected = false;
  public boolean sampleOverflow = false;
  public boolean proLicenseVerified = false;
  public boolean proLicensed = false;
  public boolean unlicensedFeatureInUse = false;
  public double proLicenseAgeSeconds = Double.POSITIVE_INFINITY;
  public double unlicensedFaultAgeSeconds = Double.POSITIVE_INFINITY;
  // Read-only diagnostics; a current-limit flag reports the controller's existing limit.
  public boolean diagnosticSignalsVerified = false;
  public double diagnosticSignalAgeSeconds = Double.POSITIVE_INFINITY;
  public String controlMode = "Unknown";
  public String motorOutputStatus = "Unknown";
  public double deviceTemperatureCelsius = Double.NaN;
  public boolean statorCurrentLimitFault = false;
  public boolean supplyCurrentLimitFault = false;
  public boolean deviceTemperatureFault = false;
  public boolean processorTemperatureFault = false;
  public double signalAgeSeconds = Double.POSITIVE_INFINITY;
  public double velocity = 0.0;
  public double velocityFilterTimeConstantSeconds = Double.NaN;
  public double torqueCurrentAmps = 0.0;
  public double torqueLimitAmps = 0.0;
  public double statorCurrentAmps = 0.0;
  public double statorLimitAmps = 0.0;
  public double voltageLimitVolts = 0.0;
  public double forwardVoltageLimitVolts = 0.0;
  public double reverseVoltageLimitVolts = 0.0;
  public double supplyCurrentAmps = 0.0;
  public double supplyLimitAmps = 0.0;
  public double supplyVoltage = 0.0;
  public double motorVoltage = 0.0;
  public double[] velocities = new double[0];
  public double[] timestamps = new double[0];
}
