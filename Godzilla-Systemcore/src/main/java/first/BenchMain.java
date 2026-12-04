package first;

import org.wpilib.framework.RobotBase;

/**
 * Entry point for the OrangeSwerve timing bench ({@link first.robot.bench.BenchRobot}), used instead of {@link Main}
 * when built with {@code -PorangeSwerveBench}. It never constructs the robot's devices. Do not add static state here.
 */
public final class BenchMain {
  private BenchMain() {}

  public static void main(String... args) {
    RobotBase.startRobot(first.robot.bench.BenchRobot::new);
  }
}
