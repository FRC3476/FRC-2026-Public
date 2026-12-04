package first.lib.subsystems.util;

import com.ctre.phoenix6.CANBus;

public class CANDeviceId {
  private final CANBusId busId;
  private final int deviceNumber;

  public CANDeviceId(int deviceNumber, CANBusId busId) {
    this(busId, deviceNumber);
  }

  public CANDeviceId(CANBusId busId, int deviceNumber) {
    this.busId = busId;
    this.deviceNumber = deviceNumber;
  }

  public CANBus getBus() {
    return busId.bus();
  }

  public int getDeviceNumber() {
    return deviceNumber;
  }

  public boolean equals(CANDeviceId other) {
    if (other instanceof CANDeviceId) {
      return other.deviceNumber == deviceNumber && other.busId.bus() == busId.bus();
    }
    return false;
  }
}
