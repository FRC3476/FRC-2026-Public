package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.intake.IntakeConstants;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

/** The intake manager's state drives the intake subsystems' default StateCommands. */
class IntakeStateWiringTest {
  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void tearDown() {
    HAL.shutdown();
  }

  private static void loops(Robot robot, int n) {
    for (int i = 0; i < n; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      robot.simulationPeriodic();
    }
  }

  @Test
  void intakeStateDrivesPivot() throws Exception {
    try (Robot robot = new Robot()) {
      Field f = Robot.class.getDeclaredField("robotContainer");
      f.setAccessible(true);
      RobotContainer container = (RobotContainer) f.get(robot);
      loops(robot, 3);
      assertEquals(IntakeState.NONE, container.getIntakeManager().getState());
      assertEquals(ClawState.NONE, container.getClawManager().getState());

      CommandScheduler.getInstance().schedule(container.getIntakeManager().setIntakeStateCommand(IntakeState.INTAKE));
      loops(robot, 3);
      assertEquals(IntakeState.INTAKE, container.getIntakeManager().getState());
      assertEquals(IntakeConstants.PIVOT_INTAKE_POSITION, container.getIntakePivot().getPositionSetpointUnits(), 1e-9);

      CommandScheduler.getInstance().schedule(container.getIntakeManager().setIntakeStateCommand(IntakeState.STOW));
      loops(robot, 3);
      assertEquals(IntakeConstants.PIVOT_UP_POSITION, container.getIntakePivot().getPositionSetpointUnits(), 1e-9);
    }
  }
}
