package first.lib.subsystems.io.disabled;

import com.ctre.phoenix6.hardware.CANcoder;

import first.lib.subsystems.config.CanCoderConfig;
import first.lib.subsystems.io.real.CanCoderIOHardware;

/**
 * A no-op implementation of CanCoderIO for disabled subsystems. Does not initialize any hardware, preventing CAN errors
 * when hardware is not present.
 */
public class DisabledCanCoderIO extends CanCoderIOHardware {
  public DisabledCanCoderIO(CanCoderConfig config) {
    super(config, CANcoder.none());
  }
}
