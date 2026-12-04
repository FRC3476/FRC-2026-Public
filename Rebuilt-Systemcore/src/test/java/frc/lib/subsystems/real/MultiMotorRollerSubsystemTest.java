package frc.lib.subsystems.real;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.RecordingMotorIO;
import frc.lib.subsystems.RecordingMotorIO.Request;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.real.MultiMotorRollerSubsystem.MotorConfig;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class MultiMotorRollerSubsystemTest {
  private static int nextName;
  private final List<MultiMotorRollerSubsystem> subsystems = new ArrayList<>();

  private record Fixture(MultiMotorRollerSubsystem roller, List<RecordingMotorIO> motors) {}

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @AfterEach
  void cleanUp() {
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    for (var subsystem : subsystems) scheduler.unregisterSubsystem(subsystem);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @ParameterizedTest
  @ValueSource(ints = {1, 2, 3})
  void requestsReachEveryIndependentMotorAndCommandSuppliersAreSampledOnce(int count) {
    var fixture = fixture(count);
    var roller = fixture.roller();
    roller.setVoltage(-7.5);
    assertRequests(fixture, new Request("Voltage", -7.5, -1));
    roller.setDutyCycle(-0.4);
    assertRequests(fixture, new Request("DutyCycle", -0.4, -1));
    roller.setVelocity(-31, 2);
    assertRequests(fixture, new Request("Velocity", -31, 2));
    roller.stop();
    assertRequests(fixture, new Request("Voltage", 0, -1));
    for (var mode : NeutralModeValue.values()) {
      roller.setNeutralMode(mode);
      for (var motor : fixture.motors()) assertEquals(mode, motor.neutralMode);
    }

    List<Function<DoubleSupplier, Command>> commands =
        List.of(
            roller::voltageCommand,
            roller::dutyCycleCommand,
            supplier -> roller.velocitySetpointCommand(supplier, 1));
    String[] modes = {"Voltage", "DutyCycle", "Velocity"};
    for (int index = 0; index < commands.size(); index++) {
      for (boolean interrupted : new boolean[] {false, true}) {
        var reads = new AtomicInteger();
        var command = commands.get(index).apply(() -> reads.incrementAndGet() * -0.25);
        assertEquals(Set.of(roller), command.getRequirements());
        command.initialize();
        assertEquals(0, reads.get());
        for (int execution = 1; execution <= 2; execution++) {
          command.execute();
          assertEquals(execution, reads.get());
          assertRequests(
              fixture, new Request(modes[index], -0.25 * execution, index == 2 ? 1 : -1));
        }
        command.end(interrupted);
        assertRequests(fixture, new Request("Voltage", 0, -1));
      }
    }
  }

  @Test
  void schedulerConflictsStopOldVelocityBeforeStartingTheNewRequest() {
    var fixture = fixture(3);
    var roller = fixture.roller();
    var scheduler = CommandScheduler.getInstance();
    scheduler.enable();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    var velocity = roller.velocitySetpointCommand(() -> 45, 2);
    var reverse = roller.voltageCommand(() -> -6);
    scheduler.schedule(velocity);
    scheduler.run();
    assertTrue(velocity.isScheduled());
    assertRequests(fixture, new Request("Velocity", 45, 2));

    scheduler.schedule(reverse);
    assertFalse(velocity.isScheduled());
    assertTrue(reverse.isScheduled());
    assertRequests(fixture, new Request("Voltage", 0, -1));
    scheduler.run();
    assertRequests(fixture, new Request("Voltage", -6, -1));
    reverse.cancel();
    assertRequests(fixture, new Request("Voltage", 0, -1));
    scheduler.run();
    assertTrue(roller.getDefaultCommand().isScheduled());
    scheduler.run();
    assertRequests(fixture, new Request("Voltage", 0, -1));
  }

  @Test
  void stopAndCoastCommandsOwnTheMechanismAndClearClosedLoopOutput() {
    var fixture = fixture(3);
    var roller = fixture.roller();
    var stop = roller.stopCommand();
    assertEquals(Set.of(roller), stop.getRequirements());
    roller.setVelocity(80, 0);
    stop.initialize();
    stop.execute();
    assertRequests(fixture, new Request("Voltage", 0, -1));
    stop.end(false);
    for (boolean interrupted : new boolean[] {false, true}) {
      var coast = roller.setCoast();
      assertEquals(Set.of(roller), coast.getRequirements());
      roller.setVelocity(80, 0);
      coast.initialize();
      assertRequests(fixture, new Request("Voltage", 0, -1));
      for (var motor : fixture.motors()) assertEquals(NeutralModeValue.Coast, motor.neutralMode);
      coast.end(interrupted);
      assertRequests(fixture, new Request("Voltage", 0, -1));
      for (var motor : fixture.motors()) assertEquals(NeutralModeValue.Brake, motor.neutralMode);
    }
  }

  @Test
  void refreshProducesMechanismMeasurementsAndPerMotorStallDecisions() {
    var fixture = fixture(3);
    var first = fixture.motors().get(0);
    var second = fixture.motors().get(1);
    var third = fixture.motors().get(2);
    first.positionRad = 10;
    second.positionRad = 20;
    third.positionRad = 30;
    first.velocityRadPerSec = -1;
    second.velocityRadPerSec = 7;
    third.velocityRadPerSec = 3;
    first.statorCurrentAmps = 50;
    second.statorCurrentAmps = 10;
    third.statorCurrentAmps = -55;
    first.supplyCurrentAmps = 2;
    second.supplyCurrentAmps = 3;
    third.supplyCurrentAmps = 4;
    first.voltage = -8;
    CTREStatusSignalManager.refreshAndReadAll();

    var roller = fixture.roller();
    assertEquals(3, roller.getVelocity(), 1e-9);
    assertEquals(10, roller.getPosition(), 1e-9);
    assertEquals("Motor0", roller.getPositionReferenceMotorName());
    assertEquals(9, roller.getTotalSupplyCurrentAmps(), 1e-9);
    assertTrue(roller.anyStalled(40, 5));
    assertFalse(roller.allStalled(40, 5));
    var snapshot = roller.getMotorMeasurements();
    assertEquals(3, snapshot.size());
    assertEquals(-8, snapshot.getFirst().voltage(), 1e-9);
    assertEquals(50, snapshot.getFirst().statorCurrentAmps(), 1e-9);
    assertThrows(UnsupportedOperationException.class, () -> snapshot.clear());

    second.velocityRadPerSec = -2;
    second.statorCurrentAmps = 45;
    CTREStatusSignalManager.refreshAndReadAll();
    assertTrue(roller.allStalled(40, 5));
    first.velocityRadPerSec = 5; // Equality is not below the speed threshold.
    second.statorCurrentAmps = 40; // Equality is not above the current threshold.
    third.velocityRadPerSec = -5;
    first.positionRad = 12;
    CTREStatusSignalManager.refreshAndReadAll();
    assertFalse(roller.anyStalled(40, 5));
    assertEquals(12, roller.getPosition(), 1e-9);
    assertEquals(10, snapshot.getFirst().positionRad(), 1e-9);
    assertEquals(7, snapshot.get(1).velocityRadPerSec(), 1e-9);
  }

  @Test
  void allConstructionDataIsValidatedBeforeAnyFactoryInvocation() {
    var invalidLists = new ArrayList<List<MotorConfig>>();
    invalidLists.add(null);
    invalidLists.add(List.of());
    invalidLists.add(Arrays.asList(new MotorConfig("Good", config(1)), null));
    for (String name : Arrays.asList(null, "", " ", "Bad/Path", "Good")) {
      invalidLists.add(
          List.of(new MotorConfig("Good", config(1)), new MotorConfig(name, config(2))));
    }
    invalidLists.add(List.of(new MotorConfig("Good", config(1)), new MotorConfig("Bad", null)));
    List<Consumer<ServoMotorSubsystemConfig>> corruptions =
        List.of(
            config -> config.fxConfig = null,
            config -> config.talonCANID = null,
            config -> config.talonCANID = new CANDeviceId(2, "missing", null),
            config -> config.talonCANID = new CANDeviceId(1, new String("roller-test-a")),
            config -> config.unit = null,
            config -> config.unit = SubsystemUnit.METERS,
            config -> config.unitToRotorRatio = 0,
            config -> config.unitToRotorRatio = -1,
            config -> config.unitToRotorRatio = Double.NaN,
            config -> config.unitToRotorRatio = Double.POSITIVE_INFINITY);
    for (var corruption : corruptions) {
      var bad = config(2);
      corruption.accept(bad);
      invalidLists.add(List.of(new MotorConfig("Good", config(1)), new MotorConfig("Bad", bad)));
    }
    var calls = new AtomicInteger();
    Function<ServoMotorSubsystemConfig, MotorIO> factory =
        config -> {
          calls.incrementAndGet();
          return new RecordingMotorIO();
        };
    for (var configs : invalidLists) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new MultiMotorRollerSubsystem("Invalid", configs, factory, 40, 5));
      assertEquals(0, calls.get());
    }
    var valid = List.of(new MotorConfig("Good", config(1)));
    for (String name : Arrays.asList(null, "", " ")) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new MultiMotorRollerSubsystem(name, valid, factory, 40, 5));
    }
    assertThrows(
        NullPointerException.class,
        () -> new MultiMotorRollerSubsystem("Invalid", valid, null, 40, 5));
    for (double threshold : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new MultiMotorRollerSubsystem("Invalid", valid, factory, threshold, 5));
      assertThrows(
          IllegalArgumentException.class,
          () -> new MultiMotorRollerSubsystem("Invalid", valid, factory, 40, threshold));
    }
    assertEquals(0, calls.get());
  }

  @Test
  void copiedConfigurationsPreserveIndependentSettingsWhenSharedGainsChange() {
    var source = config(1);
    source.fxConfig.Slot0.kP = 2;
    source.fxConfig.Slot1.kP = 90;
    source.fxConfig.MotionMagic.MotionMagicCruiseVelocity = 13;
    source.fxConfig.CurrentLimits.StatorCurrentLimit = 45;
    var second = config(2);
    second.fxConfig.Slot0.kP = 7;
    second.fxConfig.Slot1.kP = 80;
    second.fxConfig.MotionMagic.MotionMagicCruiseVelocity = 17;
    second.fxConfig.CurrentLimits.StatorCurrentLimit = 55;
    second.fxConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    var copies = new ArrayList<ServoMotorSubsystemConfig>();
    var ios = new ArrayList<RecordingMotorIO>();
    var configs = List.of(new MotorConfig("First", source), new MotorConfig("Second", second));
    var roller =
        create(
            configs,
            config -> {
              copies.add(config);
              var io = new RecordingMotorIO();
              ios.add(io);
              return io;
            });
    source.unitToRotorRatio = 999;
    source.fxConfig.Slot0.kP = 999;
    source.fxConfig.CurrentLimits.StatorCurrentLimit = 999;
    assertEquals(0.5, copies.getFirst().unitToRotorRatio, 1e-9);
    assertEquals(2, copies.getFirst().fxConfig.Slot0.kP, 1e-9);
    roller.periodic();
    for (var io : ios) assertTrue(io.gainUpdates.isEmpty());

    roller.updateVelocityGains(1, 2, 3, 4, 5, 6, 7);
    for (var io : ios) {
      assertEquals(1, io.gainUpdates.size());
      var gains = io.gainUpdates.getFirst();
      assertArrayEquals(
          new double[] {1, 2, 3, 4, 5, 6, 7},
          new double[] {gains.kP, gains.kI, gains.kD, gains.kG, gains.kS, gains.kA, gains.kV},
          1e-9);
    }
    assertEquals(999, source.fxConfig.Slot0.kP, 1e-9);
    assertEquals(7, second.fxConfig.Slot0.kP, 1e-9);
    assertEquals(90, copies.get(0).fxConfig.Slot1.kP, 1e-9);
    assertEquals(80, copies.get(1).fxConfig.Slot1.kP, 1e-9);
    assertEquals(13, copies.get(0).fxConfig.MotionMagic.MotionMagicCruiseVelocity, 1e-9);
    assertEquals(17, copies.get(1).fxConfig.MotionMagic.MotionMagicCruiseVelocity, 1e-9);
    assertEquals(45, copies.get(0).fxConfig.CurrentLimits.StatorCurrentLimit, 1e-9);
    assertEquals(55, copies.get(1).fxConfig.CurrentLimits.StatorCurrentLimit, 1e-9);
    assertEquals(InvertedValue.Clockwise_Positive, copies.get(1).fxConfig.MotorOutput.Inverted);
  }

  private Fixture fixture(int count) {
    var configs = new ArrayList<MotorConfig>();
    for (int index = 0; index < count; index++) {
      var config = config(index + 1);
      // The same device ID on a different bus is a distinct motor.
      if (index == 1) config.talonCANID = new CANDeviceId(1, "roller-test-b");
      configs.add(new MotorConfig("Motor" + index, config));
    }
    var motors = new ArrayList<RecordingMotorIO>();
    var roller =
        create(
            configs,
            config -> {
              var motor = new RecordingMotorIO();
              motors.add(motor);
              return motor;
            });
    assertEquals(count, motors.size());
    return new Fixture(roller, motors);
  }

  private MultiMotorRollerSubsystem create(
      List<MotorConfig> configs, Function<ServoMotorSubsystemConfig, MotorIO> factory) {
    var roller = new MultiMotorRollerSubsystem("RollerTest" + nextName++, configs, factory, 40, 5);
    subsystems.add(roller);
    return roller;
  }

  private static ServoMotorSubsystemConfig config(int id) {
    var config = new ServoMotorSubsystemConfig();
    config.unit = SubsystemUnit.RADIANS;
    config.unitToRotorRatio = 0.5;
    config.talonCANID = new CANDeviceId(id, "roller-test-a");
    return config;
  }

  private static void assertRequests(Fixture fixture, Request expected) {
    for (var motor : fixture.motors()) assertEquals(expected, motor.lastRequest());
  }
}
