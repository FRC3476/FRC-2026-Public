package first.config;

import org.wpilib.framework.RobotBase;

import first.lib.util.MacAddressUtil;

// TODO: swap from MacAddressUtil to SerialNumberUtil when RobotController.getSerialNumber() is implemented
// see https://github.com/wpilibsuite/SystemcoreTesting/issues/38.
public class ConfigConstants {
  public static boolean logLoopTimes = true;
  public static final boolean tuningMode = true;
  public static final boolean elasticButtonsEnabled = true;

  public static RobotIdentity robotIdentity = RobotBase.isSimulation()
      ? RobotIdentity.SIM_ROBOT_IDENTITY
      : MacAddressUtil.ROBOT_IDENTITY;

  // TODO: update these
  public static final RobotConfig ROBOT_CONFIG = switch (robotIdentity) {
    case SANDSPIT2 -> RobotConfig.SANDSPIT2;
    case ROBOT2 -> RobotConfig.FULL_ROBOT2;
  };

  public static enum Mode {
    REAL, // Running on a real robot.
    SIM, // Running a physics simulator.
    REPLAY // Replaying from a log file.
  }

  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : Mode.SIM;

  // /** Checks whether the correct robot is selected when deploying. */
  // public static class CheckDeploy {
  // public static void main(String... args) {
  // if (robot == RobotType.SIMBOT) {
  // System.err.println("Cannot deploy, invalid robot selected: " + robot);
  // System.exit(1);
  // }
  // }
  // }

  // /** Checks that the default robot is selected and tuning mode is disabled. */
  // public static class CheckPullRequest {
  // public static void main(String... args) {
  // if (robot != RobotType.DARWIN || tuningMode) {
  // System.err.println("Do not merge, non-default constants are configured.");
  // System.exit(1);
  // }
  // }
  // }

}
