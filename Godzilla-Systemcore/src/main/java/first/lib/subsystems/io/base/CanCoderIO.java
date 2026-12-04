package first.lib.subsystems.io.base;

import com.ctre.phoenix6.BaseStatusSignal;

import first.lib.subsystems.inputs.CanCoderInputs;

public interface CanCoderIO {
  void readInputs(CanCoderInputs inputs);

  void updateFrequency(double hz);

  void setMagnetOffset(double offset);

  void printAbsoluteRotations();

  double getAbsolutePositionSlow();

  void setPosition(double position);

  /** Expose status signals for centralized refresh. Default: none. */
  default BaseStatusSignal[] getStatusSignals() {
    return new BaseStatusSignal[0];
  }
}
