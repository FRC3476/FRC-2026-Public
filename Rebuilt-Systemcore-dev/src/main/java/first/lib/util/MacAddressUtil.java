package first.lib.util;

import java.net.NetworkInterface;
import java.net.SocketException;
import java.util.Enumeration;

import first.config.RobotIdentity;

/**
 * Utility class for automatically caching the SystemCore (CM5) MAC address and identifying the robot exactly once on
 * startup.
 */
public class MacAddressUtil {
  public static final String CACHED_MAC_STRING;
  public static final RobotIdentity ROBOT_IDENTITY;

  static {
    String detectedMac = "Unknown";
    RobotIdentity determinedIdentity = RobotIdentity.UNIDENTIFIED_FALLBACK_IDENTITY;

    try {
      byte[] rawMac = fetchSystemCoreMac();
      if (rawMac != null) {
        detectedMac = macToString(rawMac);
        determinedIdentity = RobotIdentity.UNIDENTIFIED_FALLBACK_IDENTITY;
        boolean matched = false;

        for (RobotIdentity candidate : RobotIdentity.values()) {
          if (candidate.getMac().equals(detectedMac)) {
            determinedIdentity = candidate;
            matched = true;
            break;
          }
        }

        if (!matched)
          System.out.println("[MacAddressUtil] Unknown MAC: " + detectedMac + ". Defaulting to " + determinedIdentity);
      }
    } catch (SocketException e) {
      System.err.println("[MacAddressUtil] Failed reading network hardware interfaces!");
      e.printStackTrace();
    }

    // Assign to final constants
    CACHED_MAC_STRING = detectedMac;
    ROBOT_IDENTITY = determinedIdentity;

    System.out.println("[MacAddressUtil] Identity verified: " + ROBOT_IDENTITY + " (" + CACHED_MAC_STRING + ")");
  }

  /**
   * Low-level method to sweep interfaces. On RPi CM5 / SystemCore, the primary hardware gigabit interface is named
   * "end0".
   */
  private static byte[] fetchSystemCoreMac() throws SocketException {
    Enumeration<NetworkInterface> interfaces = NetworkInterface.getNetworkInterfaces();

    while (interfaces.hasMoreElements()) {
      NetworkInterface netInterface = interfaces.nextElement();
      String name = netInterface.getName();

      // Checks for CM5's "end0". Kept "eth0" as a backward-compatible safety net.
      if ("end0".equals(name) || "eth0".equals(name)) {
        byte[] mac = netInterface.getHardwareAddress();
        if (mac != null) {
          return mac;
        }
      }
    }
    return null;
  }

  private static String macToString(byte[] mac) {
    StringBuilder sb = new StringBuilder();
    for (int i = 0; i < mac.length; i++) {
      sb.append(String.format("%02X%s", mac[i], (i < mac.length - 1) ? ":" : ""));
    }
    return sb.toString();
  }
}
