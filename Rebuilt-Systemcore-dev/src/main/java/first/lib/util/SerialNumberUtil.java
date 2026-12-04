package first.lib.util;

import org.wpilib.system.RobotController;

import first.config.RobotIdentity;

/**
 * Utility class for identifying the robot by the SystemCore's hardware serial number, cached once on startup.
 *
 * NOTE: As of now, RobotController.getSerialNumber() returns an empty string on SystemCore - see
 * https://github.com/wpilibsuite/SystemcoreTesting/issues/38. This class is written to work once that's fixed upstream
 * (expected source: /sys/firmware/devicetree/base/serial-number). Until then it will safely fall back to
 * UNIDENTIFIED_FALLBACK_IDENTITY and log clearly that it did so.
 */
public class SerialNumberUtil {
  public static final String CACHED_SERIAL_STRING;
  public static final RobotIdentity ROBOT_IDENTITY;

  static {
    String detectedSerial = RobotController.getSerialNumber();
    RobotIdentity determinedIdentity = RobotIdentity.UNIDENTIFIED_FALLBACK_IDENTITY;
    boolean matched = false;

    if (detectedSerial == null || detectedSerial.isBlank()) {
      System.out.println("[SerialNumberUtil] getSerialNumber() returned empty (known unimplemented on "
          + "SystemCore as of this writing). Defaulting to " + determinedIdentity);
      detectedSerial = "Unknown";
    } else {
      for (RobotIdentity candidate : RobotIdentity.values()) {
        if (candidate.getSerialNumber().equals(detectedSerial)) {
          determinedIdentity = candidate;
          matched = true;
          break;
        }
      }

      if (!matched) {
        System.out
            .println("[SerialNumberUtil] Unknown serial: " + detectedSerial + ". Defaulting to " + determinedIdentity);
      }
    }

    CACHED_SERIAL_STRING = detectedSerial;
    ROBOT_IDENTITY = determinedIdentity;

    System.out.println("[SerialNumberUtil] Identity verified: " + ROBOT_IDENTITY + " (" + CACHED_SERIAL_STRING + ")");
  }
}
