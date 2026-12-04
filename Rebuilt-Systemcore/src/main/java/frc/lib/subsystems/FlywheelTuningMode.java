package frc.lib.subsystems;

/** Output units and commutation mode are part of the fitted-gain contract. */
public enum FlywheelTuningMode {
  TORQUE_CURRENT("A", true),
  VOLTAGE("V", false),
  VOLTAGE_FOC("V", true);

  public final String outputUnit;
  public final boolean enableFOC;

  FlywheelTuningMode(String outputUnit, boolean enableFOC) {
    this.outputUnit = outputUnit;
    this.enableFOC = enableFOC;
  }

  public boolean isVoltage() {
    return this != TORQUE_CURRENT;
  }
}
