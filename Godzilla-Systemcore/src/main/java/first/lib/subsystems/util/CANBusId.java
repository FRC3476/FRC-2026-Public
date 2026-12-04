package first.lib.subsystems.util;

import com.ctre.phoenix6.CANBus;

/** Godzilla's CAN buses: the drive and mechanism CANivores and the Systemcore's own bus. */
public enum CANBusId {
  DRIVE("DRIVE"), MISC("MISC"), RIO("rio");

  private final CANBus bus;

  private CANBusId(String canbus) {
    this.bus = new CANBus(canbus);
  }

  public CANBus bus() {
    return bus;
  }
}
