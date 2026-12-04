package first.lib.subsystems.io.base;

import com.ctre.phoenix6.BaseStatusSignal;

import first.lib.subsystems.inputs.CandiInputs;

public interface CandiIO {
  void readInputs(CandiInputs inputs);

  void updateFrequency(double hz);

  /** Expose status signals for centralized refresh. Default: none. */
  default BaseStatusSignal[] getStatusSignals() {
    return new BaseStatusSignal[0];
  }
}
