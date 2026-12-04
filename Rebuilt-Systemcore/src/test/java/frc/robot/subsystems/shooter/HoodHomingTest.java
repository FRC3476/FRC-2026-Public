package frc.robot.subsystems.shooter;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.disabled.DisabledMotorIO;
import frc.lib.subsystems.motorInputs.MotorInputs;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.util.MathShared;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class HoodHomingTest {
  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final RecordingIO io = new RecordingIO();
  private final StubSensorIO sensorIO = new StubSensorIO();
  private boolean previousDisableHAL;
  private MathShared previousMathShared;
  private Hood hood;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    previousDisableHAL = Constants.disableHAL;
    Constants.disableHAL = true;
    SimHooks.pauseTiming();
    previousMathShared = MathSharedStore.getMathShared();
    MathSharedStore.setMathShared(
        new MathShared() {
          @Override
          public void reportError(String error, StackTraceElement[] stackTrace) {
            previousMathShared.reportError(error, stackTrace);
          }

          @Override
          public double getTimestamp() {
            return Timer.getTimestamp();
          }
        });
    var config = new ServoMotorSubsystemConfig();
    config.name = "HoodHomingTest";
    config.unit = SubsystemUnit.RADIANS;
    config.talonCANID = new CANDeviceId(43);
    hood = new Hood(config, io, sensorIO);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cleanup() {
    scheduler.cancelAll();
    scheduler.unregisterSubsystem(hood);
    scheduler.clearComposedCommands();
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    MathSharedStore.setMathShared(previousMathShared);
    SimHooks.resumeTiming();
    Constants.disableHAL = previousDisableHAL;
  }

  @Test
  void periodicCopiesRawSensorLevel() {
    sensorIO.high = true;
    hood.periodic();
    assertTrue(hood.isSensorHigh());

    sensorIO.high = false;
    hood.periodic();
    assertFalse(hood.isSensorHigh());
  }

  @Test
  void firstHomingAfterLongIdleDoesNotAcceptASingleStallSample() {
    Command homing = hood.zeroHoodCommand();
    SimHooks.stepTiming(5.0);
    io.current = 15;
    scheduler.schedule(homing);
    tick();

    assertTrue(homing.isScheduled());
    assertEquals(4.0, io.volts, "A pre-homing holding-current sample must not stop the motor");
    io.velocity = 0.5;
    ticks(20);
    assertEquals(0, io.zeroWrites, "The raised, moving hood must retain its encoder reference");
    assertTrue(homing.isScheduled());
  }

  @Test
  void reusedCommandRequiresFreshStallEvidenceAfterEveryShootingCycle() {
    Command homing = hood.zeroHoodCommand();
    finishAtHome(homing);
    assertEquals(1, io.zeroWrites);

    SimHooks.stepTiming(5.0);
    io.position = Units.degreesToRadians(50);
    io.current = 15;
    scheduler.schedule(homing);
    tick();
    assertEquals(4.0, io.volts, "The previous successful stall must not carry into this attempt");
    io.velocity = 0.5;
    ticks(20);
    assertTrue(homing.isScheduled());
    assertEquals(1, io.zeroWrites);
  }

  @Test
  void startupCurrentMustClearBeforeStallDetectionIsArmed() {
    Command homing = hood.zeroHoodCommand();
    io.current = 15;
    scheduler.schedule(homing);
    ticks(8); // A 160 ms startup transient is longer than the 100 ms stall debounce.
    io.velocity = 0.5;
    ticks(20);
    assertTrue(homing.isScheduled());
    assertEquals(0, io.zeroWrites);
  }

  @Test
  void sustainedHomeStallZerosOnceAndReturnsToStowedAngle() {
    Command homing = hood.zeroHoodCommand();
    finishAtHome(homing);
    assertEquals(1, io.zeroWrites);
    assertEquals(HoodConstants.kReverseLimitRads, io.zeroPosition);
    assertEquals(HoodConstants.kHoodStowedAngleRadians, io.positionTarget);
    assertEquals(0, io.volts);
  }

  @Test
  void movementOrLowCurrentBreaksTheStallConfirmationWindow() {
    Command homing = hood.zeroHoodCommand();
    scheduler.schedule(homing);
    io.velocity = 0.5;
    ticks(20);
    for (int i = 0; i < 3; i++) {
      io.current = 15;
      io.velocity = 0;
      ticks(3);
      io.velocity = i % 2 == 0 ? 0.5 : 0;
      io.current = i % 2 == 0 ? 15 : 0;
      tick();
      assertEquals(0, io.zeroWrites);
      assertTrue(homing.isScheduled());
    }
    io.position = HoodConstants.kReverseLimitRads;
    io.velocity = 0;
    io.current = 15;
    ticks(15);
    assertFalse(homing.isScheduled());
    assertEquals(1, io.zeroWrites);
  }

  @Test
  void timeoutStopsHomingWithoutChangingTheEncoderReference() {
    Command homing = hood.zeroHoodCommand();
    scheduler.schedule(homing);
    ticks(20);
    SimHooks.stepTiming(HoodConstants.zeroHoodDeadlineSeconds);
    ticks(3);
    assertFalse(homing.isScheduled());
    assertEquals(0, io.zeroWrites);
    assertEquals(0, io.volts);
  }

  @Test
  void interruptionPreservesReferenceAndAllowsTheNextHoodCommandToTakeOver() {
    Command homing = hood.zeroHoodCommand();
    scheduler.schedule(homing);
    ticks(20);
    io.current = 15;
    ticks(3);
    Command shooting = hood.positionSetpointCommand(() -> Units.degreesToRadians(50));
    scheduler.schedule(shooting);
    tick();
    assertFalse(homing.isScheduled());
    assertTrue(shooting.isScheduled());
    assertEquals(0, io.zeroWrites);
    assertEquals(0, io.volts);
    assertEquals(Units.degreesToRadians(50), io.positionTarget);
  }

  @Test
  void disableStopsHomingWithoutWritingAZero() {
    Command homing = hood.zeroHoodCommand();
    scheduler.schedule(homing);
    ticks(20);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    tick();
    assertFalse(homing.isScheduled());
    assertEquals(0, io.zeroWrites);
    assertEquals(0, io.volts);
  }

  private void finishAtHome(Command homing) {
    io.position = HoodConstants.kReverseLimitRads;
    io.velocity = 0;
    io.current = 15;
    scheduler.schedule(homing);
    ticks(30);
    assertFalse(homing.isScheduled());
  }

  private void tick() {
    SimHooks.stepTiming(0.02);
    CTREStatusSignalManager.refreshAndReadAll();
    scheduler.run();
  }

  private void ticks(int count) {
    for (int i = 0; i < count; i++) tick();
  }

  private static class StubSensorIO implements HoodSensorIO {
    boolean high;

    @Override
    public void updateInputs(HoodSensorIO.HoodSensorIOInputs inputs) {
      inputs.isHigh = high;
    }
  }

  private static class RecordingIO extends DisabledMotorIO {
    double position = Units.degreesToRadians(50);
    double velocity, current, volts, zeroPosition, positionTarget;
    int zeroWrites;

    @Override
    public void readInputs(MotorInputs inputs) {
      inputs.setPosition(position);
      inputs.setVelocity(velocity);
      inputs.setCurrentStator(current);
      inputs.setVolts(volts);
    }

    @Override
    public void setVoltageOutputIgnoringLimits(double voltage) {
      volts = voltage;
    }

    @Override
    public void setVoltageOutput(double voltage) {
      volts = voltage;
    }

    @Override
    public void setCurrentPosition(double position) {
      zeroPosition = position;
      zeroWrites++;
    }

    @Override
    public void setPositionSetpoint(double position) {
      positionTarget = position;
    }
  }
}
