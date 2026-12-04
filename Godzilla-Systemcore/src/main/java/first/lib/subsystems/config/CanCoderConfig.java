package first.lib.subsystems.config;

import com.ctre.phoenix6.configs.CANcoderConfiguration;

import first.lib.subsystems.util.CANDeviceId;

public class CanCoderConfig {
  public CANDeviceId CANID;
  public CANcoderConfiguration config = new CANcoderConfiguration();
  public String name = "";
}
