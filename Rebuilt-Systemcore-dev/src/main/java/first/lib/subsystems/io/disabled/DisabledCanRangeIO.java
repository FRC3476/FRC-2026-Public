package first.lib.subsystems.io.disabled;

import com.ctre.phoenix6.hardware.CANrange;

import first.lib.subsystems.config.CanRangeConfig;
import first.lib.subsystems.io.real.CanRangeIOHardware;

/**
 * A no-op implementation of CanRangeIO for disabled subsystems. Does not initialize any hardware, preventing CAN errors
 * when hardware is not present.
 */
public class DisabledCanRangeIO extends CanRangeIOHardware {
  public DisabledCanRangeIO(CanRangeConfig config) {
    super(config, CANrange.none());
  }
}
