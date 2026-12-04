package first.lib.subsystems.util;

import com.ctre.phoenix6.CANBus;

public enum CANBusId {
  SYSTEMCORE_0("can_s1"), SYSTEMCORE_1("can_s2"), SYSTEMCORE_2("can_s3"), SYSTEMCORE_3("can_s4"), SYSTEMCORE_4(
      "can_s5"), DRIVE("MISC");

  private final CANBus bus;

  private CANBusId(String canbus) {
    this.bus = new CANBus(canbus);
  }

  public CANBus bus() {
    return bus;
  }
}
