package first.lib.subsystems.io.disabled;

import com.ctre.phoenix6.hardware.TalonFX;

import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.io.real.TalonFXIO;

public class DisabledTalonFXIO extends TalonFXIO {
  public DisabledTalonFXIO(GenericMotorConfig config) {
    super(config, TalonFX.none());
  }
}
