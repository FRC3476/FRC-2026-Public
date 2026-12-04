package frc.robot.subsystems.feeder;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.BLine.FollowPath;
import frc.lib.BLine.Path;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.disabled.DisabledFlywheelIO;
import frc.robot.Constants;
import frc.robot.autos.AutonomousEvents;
import frc.robot.subsystems.feeder.FeederConstants.FeederState;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;

class AutonomousFeederCleanupTest {
  private static final String EVENT_KEY = "AutonomousFeederCleanupTest";
  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final RecordingIO io = new RecordingIO();
  private Feeder feeder;
  private FeederManager manager;
  private AutonomousEvents events;
  private Pose2d pose;
  private boolean oldDisableHAL;
  private boolean shooting;
  private boolean finish;
  private int eventStarts;
  private int eventExecutions;

  enum Ending {
    TELEOP,
    DISABLED,
    FINISHED,
    CANCELED
  }

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    oldDisableHAL = Constants.disableHAL;
    Constants.disableHAL = true;
    feeder =
        new Feeder(FeederConstants.kFeederConfig, io, new FlywheelIO[] {new RecordingIO()}, true);
    manager = new FeederManager(feeder, () -> shooting);
    events =
        new AutonomousEvents(
            () -> {
              shooting = false;
              manager.stopFeeder();
            });
    pose = new Pose2d(7, 4, Rotation2d.ZERO);
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cleanup() {
    scheduler.cancelAll();
    scheduler.unregisterSubsystem(feeder);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    Constants.disableHAL = oldDisableHAL;
    FollowPath.registerEventTrigger(EVENT_KEY, () -> {});
  }

  private FollowPath path() {
    return new FollowPath.Builder(
            new Subsystem() {},
            () -> pose,
            ChassisVelocities::new,
            speeds -> {},
            new PIDController(2, 0, 0),
            new PIDController(2, 0, 0),
            new PIDController(1, 0, 0))
        .build(
            new Path(
                List.of(
                    new Path.TranslationTarget(7, 4, .05),
                    new Path.EventTrigger(.5, EVENT_KEY),
                    new Path.TranslationTarget(8, 4)),
                null,
                new Path.DefaultGlobalConstraints(2, 4, 180, 360, .05, 2, .05)));
  }

  private Command routine(Command event) {
    events.register(EVENT_KEY, event);
    return events.wrap(path().andThen(Commands.waitUntil(() -> finish)));
  }

  private Command shootingEvent() {
    // Keep writing the latch, as an independently scheduled shooting event would.
    return Commands.run(
            () -> {
              eventExecutions++;
              shooting = true;
            })
        .beforeStarting(
            () -> {
              eventStarts++;
              shooting = true;
            });
  }

  private void start(Command routine) {
    scheduler.schedule(routine);
    cycles(2);
    pose = new Pose2d(7.6, 4, Rotation2d.ZERO);
    cycles(5);
    pose = new Pose2d(8, 4, Rotation2d.ZERO);
    cycles(3);
    assertTrue(routine.isScheduled(), "The routine continues after the marker's path ends");
  }

  private void end(Command routine, Ending ending) {
    switch (ending) {
      case TELEOP -> {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.notifyNewData();
        // Robot.autonomousExit cancels the routine and then stops its events before teleop.
        routine.cancel();
        events.stop();
      }
      case DISABLED -> {
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
      }
      case FINISHED -> finish = true;
      case CANCELED -> routine.cancel();
    }
    cycles(3);
    assertFalse(routine.isScheduled());
    assertStopped();
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    cycles(5);
    assertStopped();
  }

  private void cycles(int count) {
    for (int i = 0; i < count; i++) scheduler.run();
  }

  private void assertStopped() {
    assertFalse(shooting);
    assertEquals(FeederState.IDLE, manager.getFeederState());
    assertEquals(0, feeder.getVelocitySetpoint());
    assertEquals(0, io.output);
  }

  @Test
  void cancelingOnlyThePathReproducesTheOriginalFeederRunOn() {
    Command event = shootingEvent();
    FollowPath.registerEventTrigger(EVENT_KEY, event);
    Command routine = path().andThen(Commands.waitUntil(() -> finish));
    start(routine);
    routine.cancel();
    cycles(5);
    assertTrue(event.isScheduled(), "Path events are independent scheduler commands");
    assertTrue(shooting);
    assertTrue(io.output > 0, "The feeder default keeps following the leftover shooting latch");
    event.cancel();
    events.stop();
    assertStopped();
  }

  @ParameterizedTest
  @EnumSource(Ending.class)
  void shootingEventsCannotKeepFeederRunningAfterAuto(Ending ending) {
    Command routine = routine(shootingEvent());
    start(routine);
    assertEquals(1, eventStarts);
    assertTrue(io.output > 0);
    end(routine, ending);
  }

  @ParameterizedTest
  @EnumSource(Ending.class)
  void reverseLatchClearsEvenWhenStopStepWasNeverReached(Ending ending) {
    Command routine =
        routine(
            Commands.sequence(
                manager.revFeederShoot(),
                Commands.waitUntil(() -> false),
                manager.stopFeederShoot()));
    start(routine);
    assertEquals(FeederState.REVERSE, manager.getFeederState());
    assertTrue(io.output < 0);
    end(routine, ending);
  }

  @Test
  void alreadyFinishedInstantEventStillHasItsLatchedStateCleared() {
    Command routine = routine(manager.revFeederShoot());
    start(routine);
    assertTrue(io.output < 0);
    routine.cancel();
    assertStopped();
    cycles(5);
    assertStopped();
  }

  @Test
  void eventQueuedOnFinalPathTickCannotStartAfterCleanup() {
    events.register(EVENT_KEY, shootingEvent());
    Command routine = events.wrap(path());
    scheduler.schedule(routine);
    cycles(2);
    pose = new Pose2d(8, 4, Rotation2d.ZERO);
    cycles(1);
    assertFalse(routine.isScheduled());
    assertEquals(0, eventStarts);
    assertStopped();
    cycles(5);
    assertStopped();
  }

  @Test
  void activeEventCannotExecuteLaterInTheLoopThatFinishesAuto() {
    Command routine = routine(shootingEvent());
    start(routine);
    int executions = eventExecutions;
    finish = true;
    cycles(1);
    assertFalse(routine.isScheduled());
    assertEquals(executions, eventExecutions);
    assertStopped();
  }

  @Test
  void sameRoutineCanRunAgainWithoutCancelingUnrelatedCommands() {
    Command unrelated = Commands.idle();
    scheduler.schedule(unrelated);
    Command routine = routine(shootingEvent());
    start(routine);
    routine.cancel();
    assertTrue(unrelated.isScheduled());
    assertStopped();
    pose = new Pose2d(7, 4, Rotation2d.ZERO);
    start(routine);
    assertEquals(2, eventStarts);
    assertTrue(io.output > 0);
    routine.cancel();
    assertStopped();
  }

  private static class RecordingIO extends DisabledFlywheelIO {
    double output;

    @Override
    public void setVelocitySetpoint(double velocity, int slot) {
      output = velocity;
    }

    @Override
    public void setVoltageOutputFOCOff(double voltage) {
      output = voltage;
    }
  }
}
