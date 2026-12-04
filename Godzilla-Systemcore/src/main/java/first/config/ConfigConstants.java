package first.config;

import org.wpilib.framework.RobotBase;

public class ConfigConstants {
  public static boolean logLoopTimes = true;
  public static final boolean tuningMode = true;

  public static final RobotConfig ROBOT_CONFIG = RobotConfig.GODZILLA;

  public static enum Mode {
    REAL, // Running on a real robot.
    SIM, // Running a physics simulator.
    REPLAY // Replaying from a log file.
  }

  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
}
