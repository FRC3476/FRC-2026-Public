package frc.lib.util;

import org.wpilib.system.Timer;

public class RobotTime {
  public static double getTimestampSeconds() {
    return Timer.getMonotonicTimestamp();
  }
}
