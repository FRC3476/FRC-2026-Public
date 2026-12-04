package first.lib.subsystems.io.base;

import com.ctre.phoenix6.BaseStatusSignal;

import first.lib.subsystems.inputs.CanRangeInputs;

public interface CanRangeIO {
  void readInputs(CanRangeInputs inputs);

  void updateFrequency(double hz);

  String getName();

  /** Expose status signals for centralized refresh. Default: none. */
  default BaseStatusSignal[] getStatusSignals() {
    return new BaseStatusSignal[0];
  }
}
