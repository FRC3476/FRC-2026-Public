package frc.lib.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterModel;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class TalonFXFlywheelIOTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void licenseFreshnessAcceptsFourHzVersionFramesButRejectsMissingOrStaleTelemetry() {
    // October 2 hardware observation: licenses age up to 250 ms; fault ages stay near 20 ms.
    assertTrue(TalonFXFlywheelIO.isLicenseTelemetryFresh(0.25, 0.02));
    assertTrue(TalonFXFlywheelIO.isLicenseTelemetryFresh(0.01, 0.02));
    assertFalse(TalonFXFlywheelIO.isLicenseTelemetryFresh(0.4, 0.02));
    assertFalse(TalonFXFlywheelIO.isLicenseTelemetryFresh(0.25, 0.12));
    assertFalse(TalonFXFlywheelIO.isLicenseTelemetryFresh(Double.NaN, 0.02));
    assertFalse(TalonFXFlywheelIO.isLicenseTelemetryFresh(0.25, Double.POSITIVE_INFINITY));
    assertFalse(TalonFXFlywheelIO.isLicenseTelemetryFresh(-0.1, 0.02));
  }

  @Test
  void feederReductionUsesTwoRotorTurnsPerRollerTurn() {
    var config = FeederConstants.kFeederConfig;
    assertTrue(FeederConstants.VOLTAGE_GAINS_VALIDATED);
    assertEquals(2.0, config.fxConfig.Feedback.SensorToMechanismRatio, 1e-9);
    assertEquals(1.0, config.fxConfig.Feedback.RotorToSensorRatio, 1e-9);
    for (var follower : config.followers) {
      assertEquals(2.0, follower.fxConfig.Feedback.SensorToMechanismRatio, 1e-9);
    }
  }

  @Test
  void firstTrialShooterUsesFourX44MotorsWithOneToOneFeedback() {
    var config = ShooterConstants.kShooterConfig;
    assertEquals(4, config.getTotalMotorCount());
    assertSame(ShooterModel.FOC, ShooterConstants.MODEL);
    assertEquals(config.getTotalMotorCount(), ShooterConstants.MODEL.motorCount());
    assertEquals(TalonFXMotorType.KRAKEN_X44_FOC, config.motorType);
    assertEquals(1, config.fxConfig.Feedback.SensorToMechanismRatio);
    assertEquals(1, config.fxConfig.Feedback.RotorToSensorRatio);
    for (var follower : config.followers) {
      assertEquals(TalonFXMotorType.KRAKEN_X44_FOC, follower.motorType);
      assertEquals(1, follower.fxConfig.Feedback.SensorToMechanismRatio);
    }
  }

  @Test
  void focMechanismsUseSeparateGainNamespacesAndMatchingMotorModels() {
    for (var config :
        new FlywheelSubsystemConfig[] {
          ShooterConstants.kShooterConfig, FeederConstants.kFeederConfig
        }) {
      assertTrue(config.voltageFOCEnabled);
      assertEquals("VoltageFOCGains", config.gainTuningNamespace);
      assertEquals(TalonFXMotorType.KRAKEN_X44_FOC, config.motorType);
    }
  }

  @Test
  void focVoltageRequestsRetainVoltageUnitsLimitsAndRestorationWithoutModeLeakage() {
    var config = new FlywheelSubsystemConfig();
    config.talonCANID = new CANDeviceId(56);
    config.unitToRotorRatio = 2 * Math.PI;
    var io = new TalonFXFlywheelIO(config);
    try {
      var original = new TalonFXConfiguration();
      original.Voltage.PeakForwardVoltage = 12;
      original.Voltage.PeakReverseVoltage = -3;
      original.CurrentLimits.StatorCurrentLimitEnable = true;
      original.CurrentLimits.StatorCurrentLimit = 60;
      original.CurrentLimits.SupplyCurrentLimitEnable = true;
      original.CurrentLimits.SupplyCurrentLimit = 35;
      original.Slot0.kP = 0.35;
      assertTrue(io.talon.getConfigurator().apply(original).isOK());
      var baseline = new TalonFXConfiguration();
      assertTrue(io.talon.getConfigurator().refresh(baseline).isOK());
      for (var mode :
          new FlywheelTuningMode[] {FlywheelTuningMode.VOLTAGE_FOC, FlywheelTuningMode.VOLTAGE}) {
        assertTrue(io.beginTuning(mode, Double.NaN, 12, false));
        assertTrue(io.commandTuningVoltage(4));
        assertEquals(
            mode.enableFOC,
            assertInstanceOf(VoltageOut.class, io.talon.getAppliedControl()).EnableFOC);
        assertTrue(io.applyTuningGains(0.02, 0.3, 0.11));
        assertTrue(io.commandTuningVelocity(20 * Math.PI));
        var request = assertInstanceOf(VelocityVoltage.class, io.talon.getAppliedControl());
        assertEquals(mode.enableFOC, request.EnableFOC);
        assertEquals(10, request.Velocity);
        assertEquals(0, request.Slot);
        assertTrue(io.endTuning());
        var restored = new TalonFXConfiguration();
        assertTrue(io.talon.getConfigurator().refresh(restored).isOK());
        assertEquals(baseline.CurrentLimits.serialize(), restored.CurrentLimits.serialize());
        assertEquals(baseline.TorqueCurrent.serialize(), restored.TorqueCurrent.serialize());
        assertEquals(baseline.Voltage.serialize(), restored.Voltage.serialize());
        assertEquals(baseline.Slot0.serialize(), restored.Slot0.serialize());
      }
      io.setVelocitySetpoint(20 * Math.PI, 0);
      var request = assertInstanceOf(VelocityVoltage.class, io.talon.getAppliedControl());
      assertTrue(request.EnableFOC);
      assertEquals(10, request.Velocity);
    } finally {
      io.stopTuningMotor();
      io.endTuning();
      io.talon.close();
    }
  }

  @Test
  void neutralAndFollowerRequestsKeepTheSameRotorPolarity() {
    // The stationary feeder follower previously flipped its reported position on neutral /
    // follower transitions, producing a spurious -19,437 RPM tuning-abort frame.
    for (var leader :
        new FlywheelSubsystemConfig[] {
          ShooterConstants.kShooterConfig, FeederConstants.kFeederConfig
        }) {
      for (var follower : leader.followers) {
        var expected = leader.fxConfig.MotorOutput.Inverted;
        if (follower.inverted) {
          expected =
              expected == InvertedValue.Clockwise_Positive
                  ? InvertedValue.CounterClockwise_Positive
                  : InvertedValue.Clockwise_Positive;
        }
        assertEquals(expected, follower.fxConfig.MotorOutput.Inverted, follower.name);
      }
    }
  }

  @Test
  void linkedFeederLeaderAndFollowerShareTwelveVoltLimits() {
    var config = FeederConstants.kFeederConfig;
    assertEquals(12, config.fxConfig.Voltage.PeakForwardVoltage);
    assertEquals(-12, config.fxConfig.Voltage.PeakReverseVoltage);
    for (var follower : config.followers) {
      assertEquals(12, follower.fxConfig.Voltage.PeakForwardVoltage);
      assertEquals(-12, follower.fxConfig.Voltage.PeakReverseVoltage);
    }
  }

  @Test
  void bothPhysicalModelsRemainAvailableWithCorrectFourMotorAccelerationScaling() {
    for (var model : new ShooterModel[] {ShooterModel.NON_FOC, ShooterModel.FOC}) {
      var single = new ShooterModel(model.motorType(), 1, model.momentOfInertia());
      assertEquals(single.backEmfVoltsPerRps(), model.backEmfVoltsPerRps(), 1e-12);
      assertEquals(
          single.accelerationVoltsPerRpsSquared() / 4,
          model.accelerationVoltsPerRpsSquared(),
          1e-12);
    }
    assertNotEquals(
        ShooterModel.NON_FOC.backEmfVoltsPerRps(), ShooterModel.FOC.backEmfVoltsPerRps());
  }

  @Test
  void tuningChangesOnlyOwnedSettingsAndRestoresTheLiveConfiguration() {
    var config = new FlywheelSubsystemConfig();
    config.name = "TuningConfigRoundTrip";
    config.talonCANID = new CANDeviceId(59);
    config.unitToRotorRatio = 2 * Math.PI;
    config.kSignalUpdateHertz = 1000;
    var io = new TalonFXFlywheelIO(config);
    try {
      // Apply after construction: the snapshot must use live settings, not startup constants.
      var original = new TalonFXConfiguration();
      original.Slot0.kP = 2.5;
      original.Slot0.kI = 0.2;
      original.Slot0.kD = 0.1;
      original.Slot0.kS = 1.5;
      original.Slot0.kV = 0.04;
      original.Slot0.kA = 0.3;
      original.CurrentLimits.StatorCurrentLimit = 80;
      original.CurrentLimits.StatorCurrentLimitEnable = true;
      original.CurrentLimits.SupplyCurrentLimit = 40;
      original.TorqueCurrent.PeakForwardTorqueCurrent = 60;
      original.TorqueCurrent.PeakReverseTorqueCurrent = -10;
      original.MotionMagic.MotionMagicAcceleration = 77;
      original.Feedback.SensorToMechanismRatio = 43.0 / 24;
      assertTrue(io.talon.getConfigurator().apply(original).isOK());
      var baseline = new TalonFXConfiguration();
      assertTrue(io.talon.getConfigurator().refresh(baseline).isOK());

      assertTrue(io.beginTuning(FlywheelTuningMode.TORQUE_CURRENT, 40, 12, false));
      assertTrue(io.applyTuningGains(3, 2, 0.05));
      var during = new TalonFXConfiguration();
      assertTrue(io.talon.getConfigurator().refresh(during).isOK());
      assertEquals(40, during.CurrentLimits.StatorCurrentLimit, 1e-6);
      assertEquals(40, during.TorqueCurrent.PeakForwardTorqueCurrent, 1e-6);
      assertEquals(-10, during.TorqueCurrent.PeakReverseTorqueCurrent, 1e-6);
      assertEquals(3, during.Slot0.kP, 1e-6);
      assertEquals(0, during.Slot0.kI, 1e-6);
      assertEquals(77, during.MotionMagic.MotionMagicAcceleration, 1e-6);
      assertEquals(
          baseline.Feedback.SensorToMechanismRatio, during.Feedback.SensorToMechanismRatio, 1e-9);

      assertTrue(io.endTuning());
      var after = new TalonFXConfiguration();
      assertTrue(io.talon.getConfigurator().refresh(after).isOK());
      assertEquals(baseline.Slot0.serialize(), after.Slot0.serialize());
      assertEquals(baseline.CurrentLimits.serialize(), after.CurrentLimits.serialize());
      assertEquals(baseline.TorqueCurrent.serialize(), after.TorqueCurrent.serialize());
      assertEquals(baseline.MotionMagic.serialize(), after.MotionMagic.serialize());
      assertEquals(baseline.Feedback.serialize(), after.Feedback.serialize());
      assertTrue(io.talon.getTorqueCurrent().getAppliedUpdateFrequency() >= 250);
    } finally {
      io.stopTuningMotor();
      io.endTuning();
      io.talon.close();
    }
  }
}
