package frc.robot.subsystems.shooter;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.signals.InvertedValue;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.disabled.DisabledFlywheelIO;
import frc.lib.subsystems.disabled.DisabledMotorIO;
import frc.lib.subsystems.motorInputs.MotorInputs;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig.FollowerConfig;
import frc.robot.Constants;
import frc.robot.RobotState;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class ShooterVoltageControlTest {
  private boolean oldDisableHAL, oldSpinUpDisabled;
  private final RecordingIO io = new RecordingIO();
  private Shooter shooter;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    oldDisableHAL = Constants.disableHAL;
    oldSpinUpDisabled = RobotState.spinUpDisabled;
    Constants.disableHAL = true;
  }

  @AfterEach
  void cleanup() {
    CommandScheduler.getInstance().cancelAll();
    if (shooter != null) CommandScheduler.getInstance().unregisterSubsystem(shooter);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
    Constants.disableHAL = oldDisableHAL;
    RobotState.spinUpDisabled = oldSpinUpDisabled;
  }

  private void create(boolean gainsValidated) {
    create(gainsValidated, new RecordingIO[0]);
  }

  private void create(boolean gainsValidated, RecordingIO[] followers) {
    create(gainsValidated, followers, false);
  }

  private void create(boolean gainsValidated, RecordingIO[] followers, boolean foc) {
    var config = new FlywheelSubsystemConfig();
    config.voltageFOCEnabled = foc;
    config.name = "ShooterVoltageTest";
    config.unit = SubsystemUnit.RADIANS;
    config.talonCANID = new CANDeviceId(57);
    config.fxConfig.Voltage.PeakForwardVoltage = 8;
    config.fxConfig.Voltage.PeakReverseVoltage = -3;
    config.followers = new FollowerConfig[followers.length];
    java.util.Arrays.setAll(config.followers, i -> new FollowerConfig());
    shooter = new Shooter(config, io, followers, gainsValidated);
  }

  @Test
  void focShootingPrespinAndCharacterizationUseVoltageRequestsAndStopOnCancellation() {
    create(true, new RecordingIO[0], true);
    shooter.setShooterVelocity(() -> 200);
    assertTrue(io.velocityFOC);
    assertEquals(200, io.velocity);
    assertEquals(0, io.slot);
    assertEquals(0, io.feedforwardAmps, "Prespin and open shooting do not add feed current");
    RobotState.spinUpDisabled = false;
    shooter.getDefaultCommand().execute();
    assertTrue(io.velocityFOC);
    assertEquals(ShooterConstants.PRE_SHIFT_SPINUP_RadPS, io.velocity);
    var command = shooter.shooterVoltageTest(() -> 3);
    command.initialize();
    command.execute();
    command.execute();
    assertTrue(io.voltageFOC);
    assertEquals(3, io.volts);
    assertFalse(shooter.isAtSetpoint());
    command.end(true);
    assertEquals(0, io.volts);
    assertTrue(RobotState.spinUpDisabled);
  }

  @Test
  void positiveShooterCommandUsesLoadedTestMotorDirections() {
    // Physical forward direction verified during the September 30 loaded shooting tests.
    var config = ShooterConstants.kShooterConfig;
    assertEquals(InvertedValue.CounterClockwise_Positive, config.fxConfig.MotorOutput.Inverted);
    assertEquals(3, config.followers.length);
    for (var follower : config.followers) {
      assertTrue(follower.inverted, "Mounted follower motors must oppose the leader");
      assertEquals(
          InvertedValue.Clockwise_Positive,
          follower.fxConfig.MotorOutput.Inverted,
          "Neutral and follower mode must retain the same rotor polarity");
    }
  }

  @Test
  void prespinFlagGatesIdleSpinUp() {
    create(true);
    RobotState.spinUpDisabled = false;
    var enable = shooter.togglePreSpinUp();
    if (!shooter.getPreSpinUp()) {
      enable.initialize();
    }
    shooter.getDefaultCommand().execute();
    assertEquals(ShooterConstants.PRE_SHIFT_SPINUP_RadPS, io.velocity);

    shooter.togglePreSpinUp().initialize();
    assertFalse(shooter.getPreSpinUp());
    shooter.getDefaultCommand().execute();
    assertEquals(0, io.volts);
    assertEquals(0, shooter.getVelocitySetpoint());
  }

  @Test
  void shootingAndPrespinUseOnlyNonFocVoltageSlotZero() {
    create(true);
    shooter.setShooterVelocity(() -> 200);
    assertEquals(200, io.velocity);
    assertEquals(0, io.slot);
    assertEquals(200, shooter.getVelocitySetpoint());
    RobotState.spinUpDisabled = false;
    shooter.getDefaultCommand().execute();
    assertEquals(ShooterConstants.PRE_SHIFT_SPINUP_RadPS, io.velocity);
    shooter.shooterSTOP().execute();
    assertEquals(0, io.volts);
    assertEquals(0, shooter.getVelocitySetpoint());
    assertFalse(shooter.isAtSetpoint());
  }

  @Test
  void unvalidatedGainsInhibitVelocityAndCannotSignalReadyToFeed() {
    create(false);
    RobotState.spinUpDisabled = false;
    shooter.setShooterVelocity(() -> 200);
    shooter.getDefaultCommand().execute();
    assertEquals(0, io.velocityWrites);
    assertEquals(0, io.volts);
    assertFalse(shooter.isAtSetpoint());
    assertFalse(shooter.allowTunableUpdates());
  }

  @Test
  void manualVoltageStartsAtZero() {
    create(false);
    var command = shooter.shooterVoltageON();
    command.initialize();
    command.execute();
    command.execute();
    assertEquals(0, io.volts);
    command.end(true);
  }

  @Test
  void adjustableVoltageUsesFollowersAndStopsWithoutResumingPrespin() {
    var followers = new RecordingIO[] {new RecordingIO(), new RecordingIO(), new RecordingIO()};
    create(false, followers);
    RobotState.spinUpDisabled = false;
    shooter.setShooting(true);
    double[] requested = {2.5};
    var command = shooter.shooterVoltageTest(() -> requested[0]);
    command.initialize();
    command.execute();
    command.execute();
    assertEquals(2.5, io.volts);
    assertEquals(2.5, shooter.getCommandedTestVolts());
    assertTrue(shooter.isVoltageTestActive());
    assertTrue(RobotState.spinUpDisabled);
    assertFalse(shooter.getIsShooting());
    assertFalse(shooter.isAtSetpoint());
    assertEquals(0, io.velocityWrites);
    for (var follower : followers) {
      assertEquals(shooter.getCANDeviceID(), follower.leader);
      assertEquals(0, follower.voltageWrites, "Native followers must remain in follower mode");
    }
    requested[0] = 4;
    command.execute();
    assertEquals(4, io.volts);
    command.end(true);
    assertEquals(0, io.volts);
    assertEquals(0, shooter.getCommandedTestVolts());
    assertFalse(shooter.isVoltageTestActive());
    shooter.getDefaultCommand().execute();
    assertEquals(0, io.volts);
    assertEquals(0, io.velocityWrites);
  }

  @Test
  void manualVoltageHonorsConfiguredLimitsAndRejectsNonfiniteValues() {
    create(true);
    shooter.setShooterVelocity(() -> 200);
    double[] requested = {100};
    var command = shooter.shooterVoltageTest(() -> requested[0]);
    command.initialize();
    command.execute();
    command.execute();
    assertEquals(8, io.volts);
    assertEquals(0, shooter.getVelocitySetpoint());
    assertFalse(shooter.isAtSetpoint());
    requested[0] = -100;
    command.execute();
    assertEquals(-3, io.volts);
    for (double invalid :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
      requested[0] = invalid;
      command.execute();
      assertEquals(0, io.volts);
    }
    command.end(true);
  }

  @Test
  void interruptionBeforeFirstExecutionClearsTestState() {
    create(false);
    var command = shooter.shooterVoltageTest(() -> 3);
    command.initialize();
    assertTrue(shooter.isVoltageTestActive());
    command.end(true);
    assertFalse(shooter.isVoltageTestActive());
    assertEquals(0, io.volts);
  }

  @Test
  void disableCancelsVoltageAndReenableDoesNotResumeIt() {
    create(true);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    var scheduler = CommandScheduler.getInstance();
    var command = shooter.shooterVoltageTest(() -> 3);
    scheduler.schedule(command);
    scheduler.run();
    scheduler.run();
    assertEquals(3, io.volts);
    scheduler.schedule(shooter.shooterSTOP());
    scheduler.run();
    assertFalse(command.isScheduled());
    assertEquals(0, io.volts);
    assertFalse(shooter.isVoltageTestActive());
    scheduler.schedule(command);
    scheduler.run();
    scheduler.run();
    assertEquals(3, io.volts);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    scheduler.run();
    assertFalse(command.isScheduled());
    assertEquals(0, io.volts);
    assertFalse(shooter.isVoltageTestActive());
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    scheduler.run();
    scheduler.run();
    assertEquals(0, io.volts);
  }

  @Test
  void totalSupplyCurrentIncludesEveryFollower() {
    var followers = new RecordingIO[] {new RecordingIO(), new RecordingIO(), new RecordingIO()};
    create(false, followers);
    io.supplyAmps = 2;
    followers[0].supplyAmps = 3;
    followers[1].supplyAmps = 4;
    followers[2].supplyAmps = 5;
    CTREStatusSignalManager.refreshAndReadAll();
    assertEquals(14, shooter.getTotalSupplyCurrentAmps());
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void shootingCommandClearsItsLatchAndOutputWhenEnded(boolean interrupted) {
    create(true);
    var hood =
        new Hood(
            HoodConstants.kHoodConfig, new DisabledMotorIO(), new HoodSensorIODisabled());
    try {
      var manager = new ShooterManager(shooter, hood, null);
      manager.setShooterOverride(ShooterManager.ShooterOverride.PIT);
      var command = manager.startShooting();
      for (int run = 0; run < 2; run++) {
        command.initialize();
        command.execute();
        assertTrue(shooter.getIsShooting());
        assertTrue(shooter.getVelocitySetpoint() > 0);
        shooter.setIsPassing(true);
        command.end(interrupted);
        assertFalse(shooter.getIsShooting());
        assertFalse(shooter.getIsPassing());
        assertEquals(0, shooter.getVelocitySetpoint());
        assertEquals(0, io.volts);
      }
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(hood);
    }
  }

  private static class RecordingIO extends DisabledFlywheelIO {
    double velocity, volts, supplyAmps, feedforwardAmps;
    int slot, velocityWrites, voltageWrites;
    boolean velocityFOC, voltageFOC;
    CANDeviceId leader;

    @Override
    public void readInputs(MotorInputs inputs) {
      inputs.setCurrentSupply(supplyAmps);
    }

    @Override
    public void follow(CANDeviceId leader, boolean opposed) {
      this.leader = leader;
    }

    @Override
    public void setVelocitySetpointNOFOC(double velocity, int slot) {
      velocityFOC = false;
      this.velocity = velocity;
      this.slot = slot;
      velocityWrites++;
    }

    @Override
    public void setVoltageOutputFOCOff(double voltage) {
      voltageFOC = false;
      volts = voltage;
      voltageWrites++;
    }

    @Override
    public void setTorqueCurrentFOCVelocity(double velocity, int slot) {
      fail("Shooter velocity must include an explicit feedforward");
    }

    @Override
    public void setTorqueCurrentFOCVelocity(double velocity, int slot, double feedforwardAmps) {
      velocityFOC = true;
      this.velocity = velocity;
      this.slot = slot;
      this.feedforwardAmps = feedforwardAmps;
      velocityWrites++;
    }

    @Override
    public void setVelocitySetpoint(double velocity, int slot) {
      velocityFOC = true;
      this.velocity = velocity;
      this.slot = slot;
      velocityWrites++;
    }

    @Override
    public void setVoltageOutput(double voltage) {
      voltageFOC = true;
      volts = voltage;
      voltageWrites++;
    }
  }
}
