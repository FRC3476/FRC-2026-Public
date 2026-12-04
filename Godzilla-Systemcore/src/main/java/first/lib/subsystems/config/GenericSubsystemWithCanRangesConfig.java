package first.lib.subsystems.config;

import java.util.ArrayList;
import java.util.List;

/** A GenericSubsystemConfig with CANrange sensors (in the order the subsystem indexes them). */
public class GenericSubsystemWithCanRangesConfig extends GenericSubsystemConfig {
  public List<CanRangeConfig> canRangeConfigs = new ArrayList<>();

  public CanRangeConfig addCanRangeConfig() {
    CanRangeConfig c = new CanRangeConfig();
    canRangeConfigs.add(c);
    return c;
  }
}
