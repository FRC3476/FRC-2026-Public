package frc.robot.subsystems.hopper;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.disabled.DisabledMotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.robot.Constants;
import frc.robot.subsystems.hopper.HopperConstants.HopperState;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class HopperReadinessGateTest {
  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final RecordingIO io = new RecordingIO();
  private Hopper hopper;
  private HopperManager manager;
  private boolean oldDisableHal;
  private boolean shooterReady;
  private boolean feederReady;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    oldDisableHal = Constants.disableHAL;
    Constants.disableHAL = true;
    var config = new ServoMotorSubsystemConfig();
    config.name = "HopperReadinessTest";
    config.unit = SubsystemUnit.RADIANS;
    config.talonCANID = new CANDeviceId(51);
    hopper = new Hopper(config, io);
    manager = new HopperManager(hopper);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cleanup() {
    scheduler.cancelAll();
    scheduler.unregisterSubsystem(hopper);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    Constants.disableHAL = oldDisableHal;
  }

  private Command shootingGate() {
    // The normal Y, override, passing and auto paths use this same composition.
    return Commands.sequence(
            Commands.waitUntil(() -> shooterReady && feederReady),
            Commands.parallel(manager.runHopper()).until(() -> !shooterReady || !feederReady))
        .repeatedly();
  }

  private void cycles(int count) {
    for (int i = 0; i < count; i++) scheduler.run();
  }

  @Test
  void bothSpeedsMustRecoverBeforeHopperRestarts() {
    scheduler.schedule(shootingGate());
    cycles(4);
    assertEquals(0, io.volts);
    shooterReady = true;
    cycles(4);
    assertEquals(0, io.volts);
    feederReady = true;
    cycles(4);
    assertEquals(HopperState.FEEDING, manager.getHopperState());
    assertTrue(io.volts > 0);

    feederReady = false;
    cycles(2); // The manager's default motor command can run before the gate in a loop.
    assertEquals(HopperState.IDLE, manager.getHopperState());
    assertEquals(0, io.volts);
    cycles(10);
    assertEquals(0, io.volts);

    feederReady = true;
    shooterReady = false;
    cycles(4);
    assertEquals(0, io.volts);
    shooterReady = true;
    cycles(4);
    assertTrue(io.volts > 0);
    shooterReady = false;
    cycles(2);
    assertEquals(HopperState.IDLE, manager.getHopperState());
    assertEquals(0, io.volts);
  }

  @Test
  void cancellingFeedingClearsLatchedState() {
    shooterReady = feederReady = true;
    Command gate = shootingGate();
    scheduler.schedule(gate);
    cycles(5);
    assertTrue(io.volts > 0);
    gate.cancel();
    cycles(2);
    assertEquals(HopperState.IDLE, manager.getHopperState());
    assertEquals(0, io.volts);
  }

  @Test
  void disableDoesNotLeaveFeedingLatchedForReenable() {
    shooterReady = feederReady = true;
    scheduler.schedule(shootingGate());
    cycles(5);
    assertTrue(io.volts > 0);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    cycles(2);
    assertEquals(HopperState.IDLE, manager.getHopperState());
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    cycles(3);
    assertEquals(0, io.volts);
  }

  private static class RecordingIO extends DisabledMotorIO {
    double volts;

    @Override
    public void setVoltageOutput(double volts) {
      this.volts = volts;
    }
  }
}
