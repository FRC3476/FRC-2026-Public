package first.lib.subsystems.io.disabled;

import com.ctre.phoenix6.hardware.CANdi;

import first.lib.subsystems.config.CandiConfig;
import first.lib.subsystems.io.real.CandiIOHardware;

/**
 * A no-op implementation of CandiIO for disabled subsystems. Does not initialize any hardware, preventing CAN errors
 * when hardware is not present.
 */
public class DisabledCandiIO extends CandiIOHardware {
  public DisabledCandiIO(CandiConfig config) {
    super(config, CANdi.none());
  }
}
