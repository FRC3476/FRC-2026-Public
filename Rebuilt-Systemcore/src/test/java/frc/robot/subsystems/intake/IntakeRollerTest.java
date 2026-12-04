package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.signals.InvertedValue;
import frc.config.ConfigConstants;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.subsystems.IOFactory;
import frc.lib.subsystems.RecordingMotorIO;
import frc.lib.subsystems.disabled.DisabledCanCoderIO;
import frc.lib.subsystems.disabled.DisabledMotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.Controls.ElasticButton.ElasticDashboard;
import frc.robot.Constants;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

class IntakeRollerTest {
  private final List<RecordingMotorIO> ios = new ArrayList<>();
  private final List<ServoMotorSubsystemConfig> configs = new ArrayList<>();
  private IntakeRoller roller;
  private IntakePivot pivot;
  private boolean previousDisableHAL;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    previousDisableHAL = Constants.disableHAL;
    Constants.disableHAL = true; // Stable tunable defaults, independent of saved dashboard values.
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    roller =
        new IntakeRoller(
            IntakeConstants.rollerMotorConfigs(),
            config -> {
              configs.add(config);
              var io = new RecordingMotorIO();
              ios.add(io);
              return io;
            });
  }

  @AfterEach
  void cleanup() {
    var scheduler = CommandScheduler.getInstance();
    scheduler.cancelAll();
    scheduler.unregisterSubsystem(roller);
    if (pivot != null) scheduler.unregisterSubsystem(pivot);
    Constants.disableHAL = previousDisableHAL;
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @Test
  void migrationProvidesIndependentClosedLoopConfigsAndExplicitMountingDirections() {
    assertEquals(
        List.of(30, 33), configs.stream().map(c -> c.talonCANID.getDeviceNumber()).toList());
    assertEquals(
        ConfigConstants.ROBOT_CONFIG.s4CANBus().getName(),
        configs.get(0).talonCANID.getBus().getName());
    assertEquals(
        ConfigConstants.ROBOT_CONFIG.s0CANBus().getName(),
        configs.get(1).talonCANID.getBus().getName());
    assertEquals(InvertedValue.Clockwise_Positive, configs.get(0).fxConfig.MotorOutput.Inverted);
    assertEquals(
        InvertedValue.CounterClockwise_Positive, configs.get(1).fxConfig.MotorOutput.Inverted);
    for (var config : configs) {
      assertEquals(2 * Math.PI, config.unitToRotorRatio);
      assertEquals(20.0 / 12.0, config.fxConfig.Feedback.SensorToMechanismRatio, 1e-9);
      assertEquals(0.435, config.fxConfig.Slot0.kP);
      assertTrue(config.fxConfig.CurrentLimits.SupplyCurrentLimitEnable);
      assertEquals(100, config.fxConfig.CurrentLimits.SupplyCurrentLimit);
      assertInstanceOf(DisabledMotorIO.class, IOFactory.rollerMotor(config, true));
    }
    configs.get(0).fxConfig.Slot0.kP = 99;
    assertEquals(0.435, configs.get(1).fxConfig.Slot0.kP);
    assertEquals("right", roller.getPositionReferenceMotorName());
  }

  @Test
  void currentLimitsReachBothMotorsInDirectTeleopAndRepeatedAutoTeleopCycles() {
    roller.intakeFWDFunction();
    for (boolean autonomous : new boolean[] {false, true, false, true, false}) {
      int previousUpdates = ios.getFirst().currentLimitUpdates.size();
      roller.configureCurrentLimits(autonomous);
      for (int i = 0; i < ios.size(); i++) {
        var io = ios.get(i);
        assertEquals(previousUpdates + 1, io.currentLimitUpdates.size());
        var limits = io.currentLimitUpdates.getLast();
        assertTrue(limits.SupplyCurrentLimitEnable);
        assertTrue(limits.StatorCurrentLimitEnable);
        assertEquals(autonomous ? 100 : 40, limits.SupplyCurrentLimit);
        assertEquals(autonomous ? 120 : 100, limits.StatorCurrentLimit);
        assertEquals(80, limits.SupplyCurrentLowerLimit);
        assertEquals(1.0, limits.SupplyCurrentLowerTime);
        assertEquals(
            1, io.requests.size(), "Changing limits must not replace the motor request");
        assertTrue(io.gainUpdates.isEmpty(), "Changing limits must not reset velocity gains");
        assertEquals(
            limits.SupplyCurrentLimit, configs.get(i).fxConfig.CurrentLimits.SupplyCurrentLimit);
      }
      assertNotSame(configs.get(0).fxConfig.CurrentLimits, configs.get(1).fxConfig.CurrentLimits);
    }
    assertRequest("Voltage", 8);
  }

  @Test
  void managerDefaultSelectsForwardReverseAndStopAndStopsOnInterruption() {
    pivot =
        new IntakePivot(
            IntakeConstants.kIntakePivotConfig, new DisabledMotorIO(), new DisabledCanCoderIO());
    var manager = new IntakeManager(pivot, roller);
    var command = roller.getDefaultCommand();
    assertEquals(Set.of(roller), command.getRequirements());
    for (var state : IntakeManager.IntakeState.values()) {
      manager.setIntakeState(state);
      command.execute();
      double expected =
          switch (state) {
            case INTAKING -> 8;
            case EJECTING -> -8;
            default -> 0;
          };
      assertRequest("Voltage", expected);
    }
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.notifyNewData();
    manager.setIntakeState(IntakeManager.IntakeState.INTAKING);
    command.execute();
    assertRequest("Voltage", 12);
    command.end(true);
    assertRequest("Voltage", 0);
  }

  @Test
  void intakeVelocityFunctionsAndAllCommandWrappersReachBothMotors() {
    double velocity = Units.rotationsPerMinuteToRadiansPerSecond(4000);
    roller.intakeFWDVelocityFunction();
    assertRequest("Velocity", velocity);
    roller.intakeREVVelocityFunction();
    assertRequest("Velocity", -velocity);
    roller.intakeSTOPFunction();
    assertRequest("Voltage", 0);
    record Case(Command command, String mode, double value) {}
    for (var test :
        List.of(
            new Case(roller.intakeFWDCommand(), "Voltage", 8),
            new Case(roller.intakeREVCommand(), "Voltage", -8),
            new Case(roller.intakeFWDVelocityCommand(), "Velocity", velocity),
            new Case(roller.intakeREVVelocityCommand(), "Velocity", -velocity),
            new Case(roller.intakeSTOPCommand(), "Voltage", 0))) {
      test.command().execute();
      assertRequest(test.mode(), test.value());
      test.command().end(false);
      assertRequest("Voltage", 0);
    }
  }

  @Test
  void generatedDashboardUsesMechanismSpecificControlsAndNamespacedGains() throws Exception {
    Path output = Path.of("dashboard", "elastic-layout-generated.json");
    byte[] original = Files.exists(output) ? Files.readAllBytes(output) : null;
    var servoConfig = new ServoMotorSubsystemConfig();
    servoConfig.name = "Voltage Flywheel";
    servoConfig.gainTuningNamespace = "VoltageGains";
    var servo = new ServoMotorSubsystem<>(servoConfig, new DisabledMotorIO());
    try {
      var dashboard = new ElasticDashboard();
      dashboard.addTab("Roller Test", roller, servo);
      dashboard.generateDashboardJson();
      JSONObject json = (JSONObject) new JSONParser().parse(Files.readString(output));
      var topics = new ArrayList<String>();
      for (Object item : (JSONArray) json.get("tabs")) {
        JSONObject tab = (JSONObject) item;
        if (!"Roller Test".equals(tab.get("name"))) continue;
        JSONObject grid = (JSONObject) tab.get("grid_layout");
        for (Object container : (JSONArray) grid.get("containers")) {
          topics.add(
              (String) ((JSONObject) ((JSONObject) container).get("properties")).get("topic"));
        }
      }
      assertTrue(
          topics.containsAll(
              List.of(
                  "/Tuning/Intake Roller/kP",
                  "/Tuning/Intake Roller/kV",
                  "/Tuning/Intake Roller/Voltage",
                  "/Tuning/Intake Roller/AutoVoltage",
                  "/Tuning/Intake Roller/Velocity")));
      for (String key : List.of("Velo", "Accel", "Jerk")) {
        assertFalse(topics.contains("/Tuning/Intake Roller/" + key));
        assertTrue(topics.contains("/Tuning/Voltage Flywheel/" + key));
      }
      for (String gain : List.of("kP", "kI", "kD", "kG", "kS", "kA", "kV")) {
        assertTrue(topics.contains("/Tuning/Voltage Flywheel/VoltageGains/" + gain));
        assertFalse(topics.contains("/Tuning/Voltage Flywheel/" + gain));
      }
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(servo);
      if (original == null) Files.deleteIfExists(output);
      else Files.write(output, original);
    }
  }

  @Test
  void pivotStatorCurrentLimitIsEnabledAndStallCanStillTrip() {
    var limits = IntakeConstants.kIntakePivotConfig.fxConfig.CurrentLimits;
    assertTrue(limits.StatorCurrentLimitEnable);
    assertEquals(75, limits.StatorCurrentLimit);
    assertTrue(limits.SupplyCurrentLimitEnable);
    assertTrue(IntakeConstants.kIntakePivotStalledAmps < limits.StatorCurrentLimit);
    assertTrue(IntakeConstants.kIntakePivotStalledVelocityRadPS > 0);
  }

  @Test
  void packedHopperBacksTheIntakeOffInsteadOfHoldingThePinch() {
    SimHooks.pauseTiming();
    try {
      var pivotIo = new RecordingMotorIO();
      pivot =
          new IntakePivot(
              IntakeConstants.kIntakePivotConfig, pivotIo, new DisabledCanCoderIO());
      var manager = new IntakeManager(pivot, roller);
      var command = pivot.getDefaultCommand();
      manager.setIntakeState(IntakeManager.IntakeState.PUSHING_UP);

      pivotIo.positionRad = Units.degreesToRadians(30);
      pivotIo.velocityRadPerSec = 0;
      pivotIo.statorCurrentAmps = 70;
      CTREStatusSignalManager.refreshAndReadAll();
      command.execute();
      assertEquals(IntakeManager.IntakeState.PUSHING_UP, manager.getIntakeState());

      SimHooks.stepTiming(0.25);
      CTREStatusSignalManager.refreshAndReadAll();
      command.execute();
      assertEquals(IntakeManager.IntakeState.PUSHING_DOWN, manager.getIntakeState());
      assertEquals(Units.degreesToRadians(20), pivot.getPositionSetpointUnits(), 1e-6);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void movingIntakeDoesNotTreatAccelerationCurrentAsAJam() {
    SimHooks.pauseTiming();
    try {
      var pivotIo = new RecordingMotorIO();
      pivot =
          new IntakePivot(
              IntakeConstants.kIntakePivotConfig, pivotIo, new DisabledCanCoderIO());
      var manager = new IntakeManager(pivot, roller);
      var command = pivot.getDefaultCommand();
      manager.setIntakeState(IntakeManager.IntakeState.PUSHING_UP);

      pivotIo.positionRad = Units.degreesToRadians(30);
      pivotIo.velocityRadPerSec = 2;
      pivotIo.statorCurrentAmps = 70;
      CTREStatusSignalManager.refreshAndReadAll();
      command.execute();
      SimHooks.stepTiming(0.25);
      CTREStatusSignalManager.refreshAndReadAll();
      command.execute();

      assertEquals(IntakeManager.IntakeState.PUSHING_UP, manager.getIntakeState());
      assertEquals(
          IntakeConstants.kIntakeStowedAngleRad, pivot.getPositionSetpointUnits(), 1e-6);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  private void assertRequest(String mode, double value) {
    for (var io : ios) {
      assertEquals(mode, io.lastRequest().mode());
      assertEquals(value, io.lastRequest().value(), 1e-9);
    }
  }
}
