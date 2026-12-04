package frc.lib.subsystems.real;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.subsystems.CTREStatusSignalManager;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.SubsystemUnit;
import frc.lib.subsystems.motorInputs.MotorInputsAutoLogged;
import frc.lib.util.BatteryLogger;
import frc.lib.util.Controls.ElasticButton.DashboardTunable;
import frc.lib.util.LoggedTunableNumber;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

/**
 * One roller mechanism, directly controlled through all of its motors (including across CAN buses).
 * Positive radians/second and positive output must mean the same mechanism direction on every IO.
 * MotorOutput.Inverted establishes physical direction; IO performs feedback conversion. No extra
 * software sign reversal is applied here. This class intentionally exposes no position control.
 */
public class MultiMotorRollerSubsystem extends SubsystemBase implements DashboardTunable {
  /** Construction data only. Configuration is copied before the IO factory receives it. */
  public record MotorConfig(String name, ServoMotorSubsystemConfig config) {}

  /** Immutable mechanism-unit snapshot; never exposes motor IO or mutable logged inputs. */
  public record MotorMeasurements(
      String name,
      double positionRad,
      double velocityRadPerSec,
      double voltage,
      double statorCurrentAmps,
      double supplyCurrentAmps) {}

  private record Motor(
      String name, ServoMotorSubsystemConfig config, MotorIO io, MotorInputsAutoLogged inputs) {}

  private record Address(String bus, int id) {}

  private final List<Motor> motors;
  private final LoggedTunableNumber[] gains;
  private final double[] initialGains;
  private final double stallCurrentThresholdAmps;
  private final double stallVelocityThresholdRadPerSec;
  private boolean disabled;
  private boolean firstPeriodic = true;
  private String requestedMode = "Stopped";
  private double requestedSetpoint;
  private int requestedSlot = -1;

  /**
   * The factory is invoked once per validated, private configuration (normally
   * IOFactory.rollerMotor). Slot 0 dashboard gains start with the first motor's gains; editing them
   * applies shared gains to every motor. Other slots and per-controller non-gain configuration
   * remain independent.
   */
  public MultiMotorRollerSubsystem(
      String name,
      List<MotorConfig> configs,
      Function<ServoMotorSubsystemConfig, MotorIO> factory,
      double stallCurrentThresholdAmps,
      double stallVelocityThresholdRadPerSec) {
    super(
        validate(
            name, configs, factory, stallCurrentThresholdAmps, stallVelocityThresholdRadPerSec));
    this.stallCurrentThresholdAmps = stallCurrentThresholdAmps;
    this.stallVelocityThresholdRadPerSec = stallVelocityThresholdRadPerSec;
    var entries = new ArrayList<Motor>();
    for (var entry : configs) {
      var config = copyConfig(entry.config());
      config.name = name + "/" + entry.name();
      entries.add(
          new Motor(
              entry.name(),
              config,
              Objects.requireNonNull(factory.apply(config), "Motor factory returned null"),
              config.unit.getInputs()));
    }
    motors = List.copyOf(entries);
    var slot = motors.getFirst().config().fxConfig.Slot0;
    initialGains = new double[] {slot.kP, slot.kI, slot.kD, slot.kG, slot.kS, slot.kA, slot.kV};
    String[] keys = getStandardTunableKeys();
    gains = new LoggedTunableNumber[keys.length];
    for (int i = 0; i < keys.length; i++) {
      gains[i] = new LoggedTunableNumber(name + "/" + keys[i], initialGains[i]);
    }
    for (var motor : motors) {
      CTREStatusSignalManager.register(motor.io(), motor.inputs());
    }
    setDefaultCommand(stopCommand().withName(name + " Default Neutral").ignoringDisable(true));
  }

  private static String validate(
      String name,
      List<MotorConfig> configs,
      Function<ServoMotorSubsystemConfig, MotorIO> factory,
      double current,
      double velocity) {
    if (name == null || name.isBlank()) throw new IllegalArgumentException("Roller needs a name");
    if (configs == null || configs.isEmpty())
      throw new IllegalArgumentException("Roller needs motors");
    Objects.requireNonNull(factory, "Motor factory");
    validateThresholds(current, velocity);
    var names = new HashSet<String>();
    var addresses = new HashSet<Address>();
    for (var entry : configs) {
      if (entry == null
          || entry.name() == null
          || entry.name().isBlank()
          || entry.name().contains("/")
          || !names.add(entry.name())) {
        throw new IllegalArgumentException(
            "Motor entries need unique, nonblank path-segment names");
      }
      var config = entry.config();
      if (config == null || config.fxConfig == null || config.talonCANID == null) {
        throw new IllegalArgumentException("Motor needs configuration and CAN address");
      }
      if (config.unit != SubsystemUnit.RADIANS
          || !Double.isFinite(config.unitToRotorRatio)
          || config.unitToRotorRatio <= 0) {
        throw new IllegalArgumentException(
            "Roller IO must use radians and a positive finite conversion");
      }
      var bus = config.talonCANID.getBus();
      if (bus == null
          || !addresses.add(new Address(bus.getName(), config.talonCANID.getDeviceNumber()))) {
        throw new IllegalArgumentException("Duplicate or missing motor CAN bus/address");
      }
    }
    return name;
  }

  private static ServoMotorSubsystemConfig copyConfig(ServoMotorSubsystemConfig source) {
    var copy = new ServoMotorSubsystemConfig();
    copy.name = source.name;
    copy.unit = source.unit;
    copy.talonCANID = source.talonCANID;
    copy.fxConfig = source.fxConfig.clone();
    copy.unitToRotorRatio = source.unitToRotorRatio;
    copy.unitToRotorOffsetUnits = source.unitToRotorOffsetUnits;
    copy.kMinPositionUnits = source.kMinPositionUnits;
    copy.kMaxPositionUnits = source.kMaxPositionUnits;
    copy.kSignalUpdateHertz = source.kSignalUpdateHertz;
    copy.momentOfInertia = source.momentOfInertia;
    copy.motorType = source.motorType;
    return copy;
  }

  public final void setVoltage(double volts) {
    requestedMode = "Voltage";
    requestedSetpoint = volts;
    requestedSlot = -1;
    for (var motor : motors) motor.io().setVoltageOutput(volts);
  }

  public final void setDutyCycle(double dutyCycle) {
    requestedMode = "DutyCycle";
    requestedSetpoint = dutyCycle;
    requestedSlot = -1;
    for (var motor : motors) motor.io().setOpenLoopDutyCycle(dutyCycle);
  }

  public final void setVelocity(double radiansPerSecond, int slot) {
    requestedMode = "Velocity";
    requestedSetpoint = radiansPerSecond;
    requestedSlot = slot;
    for (var motor : motors) motor.io().setVelocitySetpoint(radiansPerSecond, slot);
  }

  public final void setNeutralMode(NeutralModeValue mode) {
    Objects.requireNonNull(mode);
    for (var motor : motors) motor.io().setNeutralMode(mode);
  }

  /** Apply independent copies to every controller without changing motor control requests. */
  protected final void setCurrentLimits(CurrentLimitsConfigs limits) {
    for (var motor : motors) {
      motor.config().fxConfig.CurrentLimits = limits.clone();
      motor.io().setCurrentLimitsConfigs(motor.config().fxConfig.CurrentLimits);
    }
  }

  /** Replaces every motor's prior request, including closed-loop velocity requests. */
  public final void stop() {
    setVoltage(0);
    requestedMode = "Stopped";
  }

  public Command voltageCommand(DoubleSupplier volts) {
    return runEnd(() -> setVoltage(volts.getAsDouble()), this::stop)
        .withName(getName() + " Voltage");
  }

  public Command dutyCycleCommand(DoubleSupplier dutyCycle) {
    return runEnd(() -> setDutyCycle(dutyCycle.getAsDouble()), this::stop)
        .withName(getName() + " DutyCycle");
  }

  public Command velocitySetpointCommand(DoubleSupplier velocity, int slot) {
    return runEnd(() -> setVelocity(velocity.getAsDouble(), slot), this::stop)
        .withName(getName() + " Velocity");
  }

  public Command stopCommand() {
    return runEnd(this::stop, this::stop).withName(getName() + " Stop");
  }

  public Command setCoast() {
    return startEnd(
            () -> {
              stop();
              setNeutralMode(NeutralModeValue.Coast);
            },
            () -> {
              stop();
              setNeutralMode(NeutralModeValue.Brake);
            })
        .ignoringDisable(true);
  }

  public final double getVelocity() {
    return motors.stream().mapToDouble(m -> m.inputs().getVelocity()).average().orElseThrow();
  }

  /** Uncalibrated visualization angle from the first configured motor, never an encoder average. */
  public final double getPosition() {
    return motors.getFirst().inputs().getPosition();
  }

  public final String getPositionReferenceMotorName() {
    return motors.getFirst().name();
  }

  public final List<MotorMeasurements> getMotorMeasurements() {
    return motors.stream()
        .map(
            m ->
                new MotorMeasurements(
                    m.name(),
                    m.inputs().getPosition(),
                    m.inputs().getVelocity(),
                    m.inputs().getVolts(),
                    m.inputs().getCurrentStator(),
                    m.inputs().getCurrentSupply()))
        .toList();
  }

  public final double getTotalSupplyCurrentAmps() {
    return motors.stream().mapToDouble(m -> m.inputs().getCurrentSupply()).sum();
  }

  private static void validateThresholds(double current, double velocity) {
    if (!Double.isFinite(current) || current < 0 || !Double.isFinite(velocity) || velocity < 0) {
      throw new IllegalArgumentException("Stall thresholds must be finite and nonnegative");
    }
  }

  private boolean stalled(Motor motor, double current, double velocity) {
    return Math.abs(motor.inputs().getCurrentStator()) > current
        && Math.abs(motor.inputs().getVelocity()) < velocity;
  }

  public final boolean anyStalled(double currentThresholdAmps, double velocityThresholdRadPerSec) {
    validateThresholds(currentThresholdAmps, velocityThresholdRadPerSec);
    return motors.stream()
        .anyMatch(m -> stalled(m, currentThresholdAmps, velocityThresholdRadPerSec));
  }

  public final boolean allStalled(double currentThresholdAmps, double velocityThresholdRadPerSec) {
    validateThresholds(currentThresholdAmps, velocityThresholdRadPerSec);
    return motors.stream()
        .allMatch(m -> stalled(m, currentThresholdAmps, velocityThresholdRadPerSec));
  }

  /** Shared slot 0 gains in CTRE mechanism rotations; no Motion Magic settings are modified. */
  public final void updateVelocityGains(
      double kP, double kI, double kD, double kG, double kS, double kA, double kV) {
    for (var motor : motors) {
      var slot = motor.config().fxConfig.Slot0.clone();
      slot.kP = kP;
      slot.kI = kI;
      slot.kD = kD;
      slot.kG = kG;
      slot.kS = kS;
      slot.kA = kA;
      slot.kV = kV;
      motor.config().fxConfig.Slot0 = slot;
      motor.io().setSlot0Configs(slot);
    }
  }

  @Override
  public void periodic() {
    for (var motor : motors) Logger.processInputs(getName() + "/" + motor.name(), motor.inputs());
    boolean changed = false;
    boolean differsFromConfiguration = false;
    for (int i = 0; i < gains.length; i++) {
      changed |= gains[i].hasChanged(hashCode());
      differsFromConfiguration |= gains[i].get() != initialGains[i];
    }
    if (changed && (!firstPeriodic || differsFromConfiguration)) {
      updateVelocityGains(
          gains[0].get(),
          gains[1].get(),
          gains[2].get(),
          gains[3].get(),
          gains[4].get(),
          gains[5].get(),
          gains[6].get());
    }
    firstPeriodic = false;
    Logger.recordOutput(getName() + "/RequestedMode", requestedMode);
    Logger.recordOutput(getName() + "/RequestedSetpoint", requestedSetpoint);
    Logger.recordOutput(getName() + "/RequestedSlot", requestedSlot);
    Logger.recordOutput(getName() + "/AverageVelocity", getVelocity());
    Logger.recordOutput(getName() + "/PositionReferenceMotor", getPositionReferenceMotorName());
    Logger.recordOutput(getName() + "/TotalSupplyCurrent", getTotalSupplyCurrentAmps());
    Logger.recordOutput(
        getName() + "/AnyStalled",
        anyStalled(stallCurrentThresholdAmps, stallVelocityThresholdRadPerSec));
    Logger.recordOutput(
        getName() + "/AllStalled",
        allStalled(stallCurrentThresholdAmps, stallVelocityThresholdRadPerSec));
    BatteryLogger.reportCurrentUsage(getName(), getTotalSupplyCurrentAmps());
  }

  public final boolean isDisabled() {
    return disabled;
  }

  public final boolean isEnabled() {
    return !disabled;
  }

  /** Hardware exclusion is chosen by IOFactory; this flag also removes the base default command. */
  public final void setDisabled(boolean disabled) {
    this.disabled = disabled;
    if (disabled) {
      stop();
      removeDefaultCommand();
    }
  }

  @Override
  public final String[] getStandardTunableKeys() {
    return new String[] {"kP", "kI", "kD", "kG", "kS", "kA", "kV"};
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[0];
  }
}
