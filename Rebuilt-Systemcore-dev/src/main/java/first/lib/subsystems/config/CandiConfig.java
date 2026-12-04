package first.lib.subsystems.config;

import com.ctre.phoenix6.configs.CANdiConfiguration;

import first.lib.subsystems.util.CANDeviceId;

public class CandiConfig {
  public CANDeviceId CANID;
  public CANdiConfiguration config = new CANdiConfiguration();
  public String name = "";
}
