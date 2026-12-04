package frc.lib.util.Controls.StreamDeck;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTableInstance;

class StreamDeckAlertTest {
  @Test
  void publishesAlertChangesWithoutSendablePolling() {
    var table = NetworkTableInstance.getDefault().getTable("SmartDashboard/Alerts");
    var alert = StreamDeckAlert.info("Camera connected");
    try {
      assertEquals("Alerts", table.getEntry(".type").getString(""));
      assertArrayEquals(new String[0], table.getEntry("infos").getStringArray(new String[0]));

      alert.enable();
      assertArrayEquals(
          new String[] {"Camera connected"}, table.getEntry("infos").getStringArray(new String[0]));

      alert.setMessage("Camera ready");
      assertArrayEquals(
          new String[] {"Camera ready"}, table.getEntry("infos").getStringArray(new String[0]));

      alert.disable();
      assertArrayEquals(new String[0], table.getEntry("infos").getStringArray(new String[0]));
    } finally {
      alert.disable();
    }
  }
}
