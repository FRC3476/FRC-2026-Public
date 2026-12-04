package first.lib.subsystems.config;

import com.ctre.phoenix6.configs.CANrangeConfiguration;

import first.lib.subsystems.util.CANDeviceId;

public class CanRangeConfig {
  public CANDeviceId CANID;
  public CANrangeConfiguration config = new CANrangeConfiguration();
  public String name = "";
}
