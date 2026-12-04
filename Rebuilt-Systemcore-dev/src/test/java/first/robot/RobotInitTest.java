package first.robot;

import static first.config.ConfigConstants.logLoopTimes;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import first.lib.util.LoopTimingLogger;

class RobotInitTest {
  private static boolean originalLogLoopTimes;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    originalLogLoopTimes = logLoopTimes;
    logLoopTimes = true;
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void tearDown() {
    logLoopTimes = originalLogLoopTimes;
    LoopTimingLogger.clearAllTimings();
    HAL.shutdown();
  }

  // Exactly one construction per JVM: duplicate alert IDs break a second one.
  @Test
  void robotConstructsAndRunsPeriodic() {
    LoopTimingLogger.clearAllTimings();

    // Fail loudly if the flag isn't taking effect (test would otherwise be vacuous).
    LoopTimingLogger.startTiming("Sanity");
    assertEquals(List.of("Sanity"), LoopTimingLogger.getUnfinishedTimings(), "logLoopTimes is not taking effect");
    LoopTimingLogger.endTiming("Sanity");

    try (Robot robot = assertDoesNotThrow(Robot::new)) {
      for (int i = 0; i < 10; i++) {
        SimHooks.stepTiming(0.005);

        assertDoesNotThrow(robot::robotPeriodic);
        assertDoesNotThrow(robot::simulationPeriodic);

        // Calls to start the LoopTimingLogger must be have an end call
        assertEquals(List.of(), LoopTimingLogger.getUnfinishedTimings(), "startTiming without endTiming on loop " + i);
        assertEquals(0, LoopTimingLogger.getMismatchCount(), "mismatched start/end on loop " + i);
      }
      // The robot must actually be using the loop timing logger, and must time robotPeriodic and simulationPeriodic.
      Set<String> timed = LoopTimingLogger.getTimedNames();
      assertTrue(timed.contains("RobotPeriodic"),
          "RobotPeriodic was never timed; was the LoopTimingLogger call removed?");
      assertTrue(timed.contains("SimulationPeriodic"),
          "SimulationPeriodic was never timed; was the LoopTimingLogger call removed?");
    }
  }
}
