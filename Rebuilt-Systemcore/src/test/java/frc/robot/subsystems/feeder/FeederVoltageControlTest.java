package frc.robot.subsystems.feeder;

import static org.junit.jupiter.api.Assertions.*;

import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.FlywheelTuningMode;
import frc.lib.subsystems.disabled.DisabledFlywheelIO;
import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.util.Units;

class FeederVoltageControlTest {
  private boolean oldDisableHAL;
  private final RecordingIO leader = new RecordingIO();
  private final RecordingIO follower = new RecordingIO();
  private Feeder feeder;
  private double measuredVelocity;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setup() {
    oldDisableHAL = Constants.disableHAL;
    Constants.disableHAL = true;
  }

  @AfterEach
  void cleanup() {
    if (feeder != null) CommandScheduler.getInstance().unregisterSubsystem(feeder);
    Constants.disableHAL = oldDisableHAL;
  }

  private void create(boolean validated) {
    feeder =
        new Feeder(FeederConstants.kFeederConfig, leader, new FlywheelIO[] {follower}, validated) {
          @Override
          public double getVelocity() {
            return measuredVelocity;
          }
        };
  }

  @Test
  void readinessRequiresForwardSpeedAndStillEnforcesTheVelocityTolerance() {
    create(true);
    feeder.feederDOWN();
    measuredVelocity = leader.velocity;
    assertFalse(feeder.isAtSetpoint(), "The startup reverse pulse must not permit feeding");

    feeder.feederUP();
    assertFalse(feeder.isAtSetpoint(), "Changing the target cannot make reverse motion ready");
    measuredVelocity = leader.velocity;
    assertTrue(feeder.isAtSetpoint());
    measuredVelocity = leader.velocity - Units.rotationsPerMinuteToRadiansPerSecond(180);
    assertTrue(feeder.isAtSetpoint());
    measuredVelocity = leader.velocity - Units.rotationsPerMinuteToRadiansPerSecond(210);
    assertFalse(feeder.isAtSetpoint());
  }

  @Test
  void linkedRollersUseOneFocVoltageVelocityLoopWithAnOpposedFollower() {
    create(true);
    assertEquals(41, follower.leaderId);
    assertTrue(follower.opposed);
    feeder.feederUP();
    assertEquals(
        Units.rotationsPerMinuteToRadiansPerSecond(2750 * 2.0 / 3.0), leader.velocity, 1e-9);
    assertEquals(0, leader.slot);
    assertTrue(leader.velocityFOC);
    assertEquals(0, follower.velocityWrites);
    feeder.feederDOWN();
    assertEquals(
        -Units.rotationsPerMinuteToRadiansPerSecond(2750 * 2.0 / 3.0), leader.velocity, 1e-9);
    feeder.feederSTOP();
    assertEquals(0, feeder.getVelocitySetpoint());
    assertEquals(0, leader.volts);
    assertFalse(feeder.isAtSetpoint());
  }

  @Test
  void uncalibratedFeederCannotRunOrReportReadyToFeed() {
    create(false);
    feeder.feederUP();
    feeder.feederDOWN();
    assertEquals(0, leader.velocityWrites);
    assertFalse(feeder.isAtSetpoint());
    assertFalse(feeder.allowTunableUpdates());
  }

  @Test
  void endingTuningCannotRestartTheDefaultFeedingState() {
    create(true);
    assertTrue(feeder.beginTuning(FlywheelTuningMode.VOLTAGE, 40, 8));
    assertTrue(feeder.finishTuning());
    assertFalse(feeder.hasTuningRestoreFailure());
    feeder.feederUP();
    assertEquals(0, leader.velocityWrites);
    assertFalse(feeder.hasValidatedVoltageGains());
    assertFalse(feeder.isAtSetpoint());
  }

  @Test
  void manualVoltageIsFocAndStopsOnCancellation() {
    create(false);
    var command = feeder.feederUPVoltageCommand();
    command.initialize();
    command.execute();
    assertEquals(4, leader.volts);
    assertTrue(leader.voltageFOC);
    command.end(true);
    assertEquals(0, leader.volts);
  }

  private static class RecordingIO extends DisabledFlywheelIO {
    double velocity, volts;
    int slot, velocityWrites, leaderId;
    boolean opposed, velocityFOC, voltageFOC;

    @Override
    public void follow(CANDeviceId leader, boolean opposed) {
      leaderId = leader.getDeviceNumber();
      this.opposed = opposed;
    }

    @Override
    public void setVelocitySetpointNOFOC(double velocity, int slot) {
      fail("FOC feeder must not issue non-FOC velocity requests");
    }

    @Override
    public void setVoltageOutputFOCOff(double voltage) {
      volts = voltage;
    }

    @Override
    public String checkTuningReadiness(FlywheelTuningMode mode) {
      return "";
    }

    @Override
    public boolean beginTuning(
        FlywheelTuningMode mode, double amps, double volts, boolean collect) {
      return true;
    }

    @Override
    public boolean stopTuningMotor() {
      return true;
    }

    @Override
    public boolean followForTuning(CANDeviceId leader, boolean opposed) {
      follow(leader, opposed);
      return true;
    }

    @Override
    public void setTorqueCurrentFOCVelocity(double velocity, int slot) {
      fail("Feeder must not issue Pro torque-current requests");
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
    }
  }
}
