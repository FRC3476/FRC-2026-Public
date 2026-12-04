package frc.lib.subsystems.simulation;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.TalonFXMotorType;
import frc.lib.subsystems.motorInputs.MotorInputsRadians;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

class SimRollerMotorIOTest {
  @Test
  void nativeFeedbackAndVelocityControlUseMechanismUnitsForBothMountingDirections()
      throws InterruptedException {
    assertTrue(HAL.initialize());
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    // One pair for this native lifecycle: SimTalonFXIO owns a shared simulation notifier.
    SimRollerMotorIO[] motors = {
      new SimRollerMotorIO(config(56, "s4", InvertedValue.Clockwise_Positive)),
      new SimRollerMotorIO(config(57, "s0", InvertedValue.CounterClockwise_Positive))
    };
    try {
      for (var motor : motors) {
        var inputs = new MotorInputsRadians();
        motor.overridePos(Optional.of(1.25));
        motor.overrideRPS(Optional.of(10.0));
        // Ten rotor rotations/sec through a 20:12 reduction is six mechanism rotations/sec.
        awaitMeasurement(motor, inputs, inputs::getVelocity, 12.0 * Math.PI, 0.05);
        // The plant override is already in mechanism radians; no 2pi or gearing may remain.
        awaitMeasurement(motor, inputs, inputs::getPosition, 1.25, 0.01);
        motor.overrideRPS(Optional.of(-10.0));
        awaitMeasurement(motor, inputs, inputs::getVelocity, -12.0 * Math.PI, 0.05);

        motor.overrideRPS(Optional.of(0.0));
        awaitMeasurement(motor, inputs, inputs::getVelocity, 0.0, 0.05);
        // Stay below the native controller's stall-current limiting voltage.
        motor.setVoltageOutput(2.0);
        awaitMeasurement(motor, inputs, inputs::getVolts, 2.0, 0.1);

        // Hold the feedback at zero: one mechanism rotation/sec with kP=.5 produces .5 V.
        motor.setVelocitySetpoint(2.0 * Math.PI, 0);
        awaitMeasurement(motor, inputs, inputs::getVolts, 0.5, 0.1);
        motor.setSlot0Configs(new Slot0Configs().withKP(2.0));
        awaitMeasurement(motor, inputs, inputs::getVolts, 2.0, 0.1);
        motor.setNeutralMode(NeutralModeValue.Brake);
        awaitMeasurement(motor, inputs, inputs::getVolts, 2.0, 0.1);

        // Zero voltage must replace the active closed-loop request.
        motor.setVoltageOutput(0.0);
        awaitMeasurement(motor, inputs, inputs::getVolts, 0.0, 0.05);

        // Release the forced feedback and check the real plant/controller polarity both ways.
        motor.overridePos(Optional.empty());
        motor.overrideRPS(Optional.empty());
        for (int direction : new int[] {1, -1}) {
          motor.setVoltageOutput(direction * 2.0);
          awaitStable(
              motor,
              inputs,
              () -> direction * inputs.getVelocity() > 1.0,
              () ->
                  "Expected velocity in direction "
                      + direction
                      + ", measured "
                      + inputs.getVelocity());
        }
        motor.setVoltageOutput(0.0);
        awaitMeasurement(motor, inputs, inputs::getVolts, 0.0, 0.05);
      }
    } finally {
      for (var motor : motors) {
        motor.setVoltageOutput(0.0);
        motor.overridePos(Optional.of(0.0));
        motor.overrideRPS(Optional.of(0.0));
      }
      DriverStationSim.resetData();
      DriverStationSim.notifyNewData();
    }
  }

  private static ServoMotorSubsystemConfig config(int id, String bus, InvertedValue inverted) {
    var config = new ServoMotorSubsystemConfig();
    config.name = "Native roller test " + id;
    config.talonCANID = new CANDeviceId(id, bus);
    config.unit = SubsystemUnit.RADIANS;
    config.unitToRotorRatio = 2.0 * Math.PI;
    config.motorType = TalonFXMotorType.KRAKEN_X60;
    config.momentOfInertia = 0.001;
    config.fxConfig.Feedback.SensorToMechanismRatio = 20.0 / 12.0;
    config.fxConfig.MotorOutput.Inverted = inverted;
    config.fxConfig.Slot0.kP = 0.5;
    return config;
  }

  private static void awaitMeasurement(
      SimRollerMotorIO motor,
      MotorInputsRadians inputs,
      DoubleSupplier measurement,
      double expected,
      double tolerance)
      throws InterruptedException {
    awaitStable(
        motor,
        inputs,
        () -> Math.abs(measurement.getAsDouble() - expected) <= tolerance,
        () ->
            "Expected "
                + expected
                + " +/- "
                + tolerance
                + ", measured "
                + measurement.getAsDouble());
  }

  private static void awaitStable(
      SimRollerMotorIO motor,
      MotorInputsRadians inputs,
      BooleanSupplier condition,
      Supplier<String> failureMessage)
      throws InterruptedException {
    long deadline = System.nanoTime() + 2_000_000_000L;
    int consecutiveMatches = 0;
    do {
      Unmanaged.feedEnable(0.1);
      Thread.sleep(20);
      BaseStatusSignal.refreshAll(motor.getStatusSignals());
      motor.readInputs(inputs);
      consecutiveMatches = condition.getAsBoolean() ? consecutiveMatches + 1 : 0;
      // Several publications prevent a stale pre-configuration sample from passing the check.
      if (consecutiveMatches >= 5) return;
    } while (System.nanoTime() < deadline);
    assertTrue(consecutiveMatches >= 5, failureMessage);
  }
}
