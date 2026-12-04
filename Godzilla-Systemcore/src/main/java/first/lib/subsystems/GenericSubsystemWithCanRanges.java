package first.lib.subsystems;

import org.littletonrobotics.junction.Logger;

import first.lib.subsystems.config.GenericSubsystemWithCanRangesConfig;
import first.lib.subsystems.inputs.CanRangeInputsAutoLogged;
import first.lib.subsystems.io.IOFactory;
import first.lib.subsystems.io.base.CanRangeIO;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.subsystems.util.CTREStatusSignalManager;

/** A GenericSubsystem with CANrange sensors, indexed in the order of the config's canRangeConfigs. */
public class GenericSubsystemWithCanRanges<U extends MotorIO> extends GenericSubsystem<U> {
  protected final CanRangeInputsAutoLogged[] canRangeInputs;
  protected final CanRangeIO[] canRangeIOs;

  public GenericSubsystemWithCanRanges(GenericSubsystemWithCanRangesConfig config, boolean disabled) {
    super(config, disabled);
    int n = config.canRangeConfigs.size();
    canRangeInputs = new CanRangeInputsAutoLogged[n];
    canRangeIOs = new CanRangeIO[n];
    for (int i = 0; i < n; i++) {
      canRangeInputs[i] = new CanRangeInputsAutoLogged();
      canRangeIOs[i] = IOFactory.canRange(config.canRangeConfigs.get(i), disabled);
      CTREStatusSignalManager.register(canRangeIOs[i], canRangeInputs[i]);
    }
  }

  @Override
  protected void processInputs() {
    super.processInputs();
    for (int i = 0; i < canRangeIOs.length; i++) {
      Logger.processInputs(getName() + "/canRange" + i, canRangeInputs[i]);
    }
  }

  public boolean isTripped(int canRange) {
    return canRange < canRangeIOs.length && canRangeInputs[canRange].isTripped;
  }

  public double distance(int canRange) {
    return canRange < canRangeIOs.length ? canRangeInputs[canRange].distanceMeters : 0.0;
  }

  public boolean isConnected(int canRange) {
    return canRange < canRangeIOs.length && canRangeInputs[canRange].isConnected;
  }
}
