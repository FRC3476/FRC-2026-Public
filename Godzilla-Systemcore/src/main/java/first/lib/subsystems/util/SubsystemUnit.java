package first.lib.subsystems.util;

import first.lib.subsystems.inputs.MotorInputsAutoLogged;
import first.lib.subsystems.inputs.MotorInputsGenericAutoLogged;
import first.lib.subsystems.inputs.MotorInputsMetersAutoLogged;
import first.lib.subsystems.inputs.MotorInputsRadiansAutoLogged;

public enum SubsystemUnit {
  METERS("Meters"), RADIANS("Radians"), GENERIC("Units");

  private final String unitName;

  SubsystemUnit(String unitName) {
    this.unitName = unitName;
  }

  public String getUnitName() {
    return unitName;
  }

  public MotorInputsAutoLogged getInputs() {
    switch (this) {
      case METERS:
        return new MotorInputsMetersAutoLogged();
      case RADIANS:
        return new MotorInputsRadiansAutoLogged();
      default:
        return new MotorInputsGenericAutoLogged();
    }
  }
}
