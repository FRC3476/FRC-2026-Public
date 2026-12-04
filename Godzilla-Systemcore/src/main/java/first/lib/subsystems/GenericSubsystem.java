package first.lib.subsystems;

import first.lib.subsystems.io.simulation.SimTalonFXIO;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.FollowMode;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.io.IOFactory;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.subsystems.util.CTREStatusSignalManager;
import first.lib.util.BatteryLogger;
import first.lib.util.CTREUtil;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.LoopTimingLogger;
import first.lib.util.MotorStallDetection;
import first.lib.util.Util;
import first.lib.util.controls.elasticbutton.DashboardTunable;
import first.lib.subsystems.inputs.MotorInputsAutoLogged;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.function.ToDoubleFunction;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.ParallelDeadlineGroup;
import org.wpilib.command2.WaitUntilCommand;

public class GenericSubsystem<U extends MotorIO> extends BaseSubsystem implements DashboardTunable {
  protected List<MotorInputsAutoLogged> inputs = new ArrayList<>();
  protected List<MotorIO> ios = new ArrayList<>();
  protected final GenericSubsystemConfig config;

  protected double positionSetpointUnits = 0.0;
  protected double velocitySetpointUnitsPerSecond = 0.0;
  protected final String unitName;

  // Tunable numbers for manual testing
  private LoggedTunableNumber subsystemkP;
  private LoggedTunableNumber subsystemkI;
  private LoggedTunableNumber subsystemkD;
  private LoggedTunableNumber subsystemkG;
  private LoggedTunableNumber subsystemkS;
  private LoggedTunableNumber subsystemkA;
  private LoggedTunableNumber subsystemkV;
  private LoggedTunableNumber subsystemVelo;
  private LoggedTunableNumber subsystemAccel;
  private LoggedTunableNumber subsystemJerk;
  private boolean firstPeriodicLoop = true;

  public GenericSubsystem(GenericSubsystemConfig config, boolean disabled) {
    super(config.name, disabled);
    this.config = config;
    unitName = config.unit.getUnitName();

    validateConfig();

    for (GenericMotorConfig m : config.motorConfigs) {
      inputs.add(config.unit.getInputs());
      ios.add(IOFactory.motor(m, isDisabled()));
    }
    for (int i = 0; i < ios.size(); i++) {
      CTREStatusSignalManager.register(ios.get(i), inputs.get(i));
    }

    if (config.followMode == FollowMode.FOLLOW) {
      int leadMotorIndex = getLeadMotorIndex(config.motorConfigs);
      for (int i = 0; i < config.motorConfigs.size(); i++) {
        if (i != leadMotorIndex) {
          ios.get(i).follow(config.motorConfigs.get(leadMotorIndex).talonCANID,
              config.motorConfigs.get(leadMotorIndex).fxConfig.MotorOutput.Inverted != config.motorConfigs
                  .get(i).fxConfig.MotorOutput.Inverted);
        }
      }
    }
    // In sim, motors on one mechanism share the leader's plant (they are geared together on the robot).
    if (config.followMode == FollowMode.FOLLOW || config.followMode == FollowMode.MULTI_BUS) {
      int plantIndex = Math.max(0, getLeadMotorIndex(config.motorConfigs));
      if (ios.get(plantIndex) instanceof SimTalonFXIO plant) {
        for (MotorIO m : ios) {
          if (m instanceof SimTalonFXIO sim) {
            sim.sharePlantWith(plant);
          }
        }
      }
    }
    System.out.println("======== " + getName() + " Online ========");

    subsystemkP = new LoggedTunableNumber(getName() + "/kP", config.motorConfigs.getFirst().fxConfig.Slot0.kP);
    subsystemkI = new LoggedTunableNumber(getName() + "/kI", config.motorConfigs.getFirst().fxConfig.Slot0.kI);
    subsystemkD = new LoggedTunableNumber(getName() + "/kD", config.motorConfigs.getFirst().fxConfig.Slot0.kD);
    subsystemkG = new LoggedTunableNumber(getName() + "/kG", config.motorConfigs.getFirst().fxConfig.Slot0.kG);
    subsystemkS = new LoggedTunableNumber(getName() + "/kS", config.motorConfigs.getFirst().fxConfig.Slot0.kS);
    subsystemkA = new LoggedTunableNumber(getName() + "/kA", config.motorConfigs.getFirst().fxConfig.Slot0.kA);
    subsystemkV = new LoggedTunableNumber(getName() + "/kV", config.motorConfigs.getFirst().fxConfig.Slot0.kV);
    subsystemVelo = new LoggedTunableNumber(getName() + "/Velo",
        config.motorConfigs.getFirst().fxConfig.MotionMagic.MotionMagicCruiseVelocity);
    subsystemAccel = new LoggedTunableNumber(getName() + "/Accel",
        config.motorConfigs.getFirst().fxConfig.MotionMagic.MotionMagicAcceleration);
    subsystemJerk = new LoggedTunableNumber(getName() + "/Jerk",
        config.motorConfigs.getFirst().fxConfig.MotionMagic.MotionMagicJerk);

    setDefaultCommand(voltageCommand(() -> 0.0).withName(getName() + " Default Command Neutral").ignoringDisable(true));
  }

  private void validateConfig() {
    if (config.motorConfigs.size() == 0) {
      throw new IllegalStateException(
          "A `GenericSubsystemConfig` must have at least one `GenericMotorConfig` added. Call `GenericSubsystemConfig.addMotorConfig` or `GenericSubsystemConfig.addLeadMotorConfig`.");
    }
    if (config.followMode == FollowMode.NONE && config.motorConfigs.size() > 1) {
      throw new IllegalStateException("NONE follow mode with more than one.");
    }
    if (config.followMode == FollowMode.MULTI_BUS && config.motorConfigs.size() <= 1) {
      throw new IllegalStateException("MULTI_BUS follow mode with less than two motors.");
    }
    if (config.followMode == FollowMode.FOLLOW && config.motorConfigs.size() <= 1) {
      throw new IllegalStateException("FOLLOW follow mode with less than two motors.");
    }
    if (config.followMode == FollowMode.FOLLOW) {
      long leadCount = config.motorConfigs.stream().filter(m -> m.isLeadMotor()).count();
      if (leadCount == 0) {
        throw new IllegalStateException("No lead motor found in the list.");
      }
      if (leadCount > 1) {
        throw new IllegalStateException("Multiple lead motors found in the list.");
      }
    }
    if (config.followMode == FollowMode.MULTI_BUS || config.followMode == FollowMode.FOLLOW) {
      CTREUtil.requireDistinctButEquivalent(config.motorConfigs.stream().map(m -> m.fxConfig).toList());
    }
    for (GenericMotorConfig m : config.motorConfigs) {
      CTREUtil.requireSaneCurrentLimits(m.fxConfig);
    }
  }

  public int getLeadMotorIndex(List<GenericMotorConfig> motors) {
    for (int i = 0; i < motors.size(); i++) {
      if (motors.get(i).isLeadMotor()) {
        return i;
      }
    }
    return -1;
  }

  @Override
  public void periodic() {
    LoopTimingLogger.startTiming(getName());
    super.periodic();

    // IO refresh is handled centrally by CTREStatusSignalManager.refreshAndReadAll()
    // which is called once per robot loop from Robot.robotPeriodic. Here we only
    // process the inputs that have already been populated by the manager.
    processInputs();

    boolean subsystemkPChanged = subsystemkP.hasChanged(hashCode());
    boolean subsystemkIChanged = subsystemkI.hasChanged(hashCode());
    boolean subsystemkDChanged = subsystemkD.hasChanged(hashCode());
    boolean subsystemkGChanged = subsystemkG.hasChanged(hashCode());
    boolean subsystemkSChanged = subsystemkS.hasChanged(hashCode());
    boolean subsystemkAChanged = subsystemkA.hasChanged(hashCode());
    boolean subsystemkVChanged = subsystemkV.hasChanged(hashCode());
    boolean subsystemVeloChanged = subsystemVelo.hasChanged(hashCode());
    boolean subsystemAccelChanged = subsystemAccel.hasChanged(hashCode());
    boolean subsystemJerkChanged = subsystemJerk.hasChanged(hashCode());

    if (firstPeriodicLoop) {
      firstPeriodicLoop = false;
    } else if (subsystemkPChanged || subsystemkIChanged || subsystemkDChanged || subsystemkGChanged
        || subsystemkSChanged || subsystemkAChanged || subsystemkVChanged || subsystemVeloChanged
        || subsystemAccelChanged || subsystemJerkChanged) {
      updateGains(subsystemkP.get(), subsystemkI.get(), subsystemkD.get(), subsystemkG.get(), subsystemkS.get(),
          subsystemkA.get(), subsystemkV.get(), subsystemVelo.get(), subsystemAccel.get(), subsystemJerk.get());
    }

    reportPowerUsage();

    Logger.recordOutput(getName() + "/Current Command",
        (getCurrentCommand() == null) ? "Default" : getCurrentCommand().getName());
    LoopTimingLogger.endTiming(getName());
  }

  private double averageConnected(ToDoubleFunction<MotorInputsAutoLogged> getter) {
    double sum = 0.0;
    int connectedMotors = 0;
    for (MotorInputsAutoLogged i : inputs) {
      if (i.getConnected()) {
        sum += getter.applyAsDouble(i);
        connectedMotors++;
      }
    }
    return connectedMotors == 0 ? getter.applyAsDouble(inputs.getFirst()) : sum / connectedMotors;
  }

  private void forEachCommanded(Consumer<MotorIO> action) {
    for (MotorIO m : (config.followMode == FollowMode.FOLLOW ? List.of(ios.getFirst()) : ios))
      action.accept(m);
  }

  private void forEachMotor(Consumer<MotorIO> action) {
    for (MotorIO m : ios)
      action.accept(m);
  }

  protected void processInputs() {
    if (inputs.size() == 1) {
      Logger.processInputs(getName(), inputs.getFirst());
    } else {
      for (int i = 0; i < inputs.size(); i++) {
        Logger.processInputs(getName() + "/" + config.motorConfigs.get(i).name, inputs.get(i));
      }
    }
  }

  protected void updateGains(double kP, double kI, double kD, double kG, double kS, double kA, double kV, double velo,
      double accel, double jerk) {
    forEachMotor(m -> m.updatePIDFFMM(kP, kI, kD, kG, kS, kA, kV, velo, accel, jerk));
  }

  protected void reportPowerUsage() {
    if (inputs.size() == 1) {
      BatteryLogger.reportCurrentUsage(getName(), inputs.getFirst().getCurrentSupply());
    } else {
      for (int i = 0; i < inputs.size(); i++) {
        BatteryLogger.reportCurrentUsage(getName() + "/" + config.motorConfigs.get(i).name,
            inputs.get(i).getCurrentSupply());
      }
    }
  }

  public List<CANDeviceId> getCANDeviceIDs() {
    List<CANDeviceId> CANIDs = new ArrayList<>();
    for (GenericMotorConfig motorConfig : config.motorConfigs) {
      CANIDs.add(motorConfig.talonCANID);
    }
    return CANIDs;
  }

  protected void setMotionMagicConfig(MotionMagicConfigs config) {
    forEachMotor(m -> m.setMotionMagicConfig(config));
  }

  protected void setOpenLoopDutyCycleImpl(double dutyCycle) {
    Logger.recordOutput(getName() + "/API/setOpenLoopDutyCycle/dutyCycle", dutyCycle);
    forEachCommanded(m -> m.setOpenLoopDutyCycle(dutyCycle));
  }

  protected void setVoltageImpl(double voltage) {
    Logger.recordOutput(getName() + "/API/setVoltageImpl/SetVolts", voltage);
    forEachCommanded(m -> m.setVoltageOutput(voltage));
  }

  protected void setVoltageIgnoringLimitsImpl(double voltage) {
    Logger.recordOutput(getName() + "/API/setVoltageImpl/SetVolts", voltage);
    forEachCommanded(m -> m.setVoltageOutputIgnoringLimits(voltage));
  }

  protected void setPositionSetpointImpl(double units) {
    positionSetpointUnits = units;
    Logger.recordOutput(getName() + "/API/setPositionSetpointImp/Set" + unitName, units);
    forEachCommanded(m -> m.setPositionSetpoint(units));
  }

  protected void setNeutralModeImpl(NeutralModeValue mode) {
    Logger.recordOutput(getName() + "/API/setNeutralModeImpl/Mode", mode);
    forEachMotor(m -> m.setNeutralMode(mode));
  }

  protected void setMotionMagicSetpointImpl(double units, int slot) {
    positionSetpointUnits = units;
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImp/Set" + unitName, units);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImp/Slot", slot);
    forEachCommanded(m -> m.setMotionMagicSetpoint(units, slot));
  }

  protected void setMotionMagicSetpointImpl(double units, MotionMagicConfigs config, int slot) {
    positionSetpointUnits = units;
    double velocity = config.MotionMagicCruiseVelocity;
    double acceleration = config.MotionMagicAcceleration;
    double jerk = config.MotionMagicJerk;

    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Set" + unitName, units);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Velocity", velocity);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Accel", acceleration);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Jerk", jerk);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Slot", slot);
    forEachCommanded(m -> m.setMotionMagicSetpoint(units, velocity, acceleration, jerk, slot));
  }

  protected void setMotionMagicSetpointImpl(double units, MotionMagicConfigs config, double feedfowards, int slot) {
    positionSetpointUnits = units;
    double velocity = config.MotionMagicCruiseVelocity;
    double acceleration = config.MotionMagicAcceleration;
    double jerk = config.MotionMagicJerk;

    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Set" + unitName, units);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Velocity", velocity);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Accel", acceleration);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Jerk", jerk);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Slot", slot);
    Logger.recordOutput(getName() + "/API/setMotionMagicSetpointImpDynamic/Feedforwards", feedfowards);
    forEachCommanded(m -> m.setMotionMagicSetpoint(units, velocity, acceleration, jerk, slot, feedfowards));
  }

  protected void setVelocitySetpointImpl(double unitsPerSecond, int slot) {
    velocitySetpointUnitsPerSecond = unitsPerSecond;
    Logger.recordOutput(getName() + "/API/setVelocitySetpointImpl/Set" + unitName + "PerSecond", unitsPerSecond);
    forEachCommanded(m -> m.setVelocitySetpoint(unitsPerSecond, slot));
  }

  protected void setTorqueCurrentFOCImpl(double current) {
    Logger.recordOutput(getName() + "/API/setTorqueCurrentFOC/SetAmps", current);
    forEachCommanded(m -> m.setTorqueCurrentFOC(current));
  }

  protected void setTorqueCurrentFOCVelocityImpl(double unitsPerSecond, int slot) {
    velocitySetpointUnitsPerSecond = unitsPerSecond;
    Logger.recordOutput(getName() + "/API/setTorqueCurrentFOCVelocity/Set" + unitName + "PerSecond", unitsPerSecond);
    forEachCommanded(m -> m.setTorqueCurrentFOCVelocity(unitsPerSecond, slot));
  }

  public double getPosition() {
    return averageConnected(MotorInputsAutoLogged::getPosition);
  }

  public double getVelocity() {
    return averageConnected(MotorInputsAutoLogged::getVelocity);
  }

  /** The closed-loop reference's slope (units/s): under MotionMagic, the profile's planned velocity. */
  public double getReferenceVelocity() {
    return averageConnected(MotorInputsAutoLogged::getReferenceVelocity);
  }

  public double getCurrentStator() {
    return averageConnected(MotorInputsAutoLogged::getCurrentStator);
  }

  public double getCurrentStatorAmps() {
    return averageConnected(MotorInputsAutoLogged::getCurrentStator);
  }

  public double getCurrentSupplyAmps() {
    return averageConnected(MotorInputsAutoLogged::getCurrentSupply);
  }

  public double getPositionSetpointUnits() {
    return positionSetpointUnits;
  }

  public double getVelocitySetpointUnitsPerSecond() {
    return velocitySetpointUnitsPerSecond;
  }

  protected void setCurrentPositionAsZero() {
    forEachMotor(m -> m.setCurrentPositionAsZero());
  }

  public void setCurrentPosition(double positionUnits) {
    forEachMotor(m -> m.setCurrentPosition(positionUnits));
  }

  public void setStatorCurrentLimit(double currentAmps) {
    forEachMotor(m -> m.setStatorCurrentLimit(currentAmps));
  }

  public void setSupplyCurrentLimit(double currentAmps) {
    forEachMotor(m -> m.setSupplyCurrentLimit(currentAmps));
  }

  public boolean isMotorStalled(double currentLimitAmps, double velocityLimitUnitsPerSecond) {
    for (MotorInputsAutoLogged motorInput : inputs) {
      if (motorInput.getConnected() && MotorStallDetection.isMotorStalled(motorInput.getCurrentStator(),
          motorInput.getVelocity(), currentLimitAmps, velocityLimitUnitsPerSecond)) {
        return true;
      }
    }
    return false;
  }

  public List<String> getStalledMotors(double currentLimitAmps, double velocityLimit) {
    List<String> stalledMotors = new ArrayList<>();
    if (inputs.size() == 1) {
      if (inputs.getFirst().getConnected() && MotorStallDetection.isMotorStalled(inputs.getFirst().getCurrentStator(),
          inputs.getFirst().getVelocity(), currentLimitAmps, velocityLimit)) {
        stalledMotors.add(getName());
      }
    } else {
      for (int i = 0; i < inputs.size(); i++) {
        if (inputs.get(i).getConnected() && MotorStallDetection.isMotorStalled(inputs.get(i).getCurrentStator(),
            inputs.get(i).getVelocity(), currentLimitAmps, velocityLimit)) {
          stalledMotors.add(config.motorConfigs.get(i).name);
        }
      }
    }
    return stalledMotors;
  }

  protected void setEnableSoftLimitsImpl(boolean fwd, boolean rev) {
    forEachMotor(m -> m.setEnableSoftLimits(fwd, rev));
  }

  public Command setMotionMagicConfigCommand(MotionMagicConfigs configs) {
    // Not taking requirements is intentional here.
    return new InstantCommand(() -> setMotionMagicConfig(configs));
  }

  public Command dutyCycleCommand(DoubleSupplier dutyCycle) {
    return runEnd(() -> {
      setOpenLoopDutyCycleImpl(dutyCycle.getAsDouble());
    }, () -> {
      setOpenLoopDutyCycleImpl(0.0);
    }).withName(getName() + " DutyCycleControl");
  }

  public Command dutyCycleCommandNoEnd(DoubleSupplier dutyCycle) {
    return runEnd(() -> {
      setOpenLoopDutyCycleImpl(dutyCycle.getAsDouble());
    }, () -> {}).withName(getName() + " DutyCycleControl");
  }

  public Command voltageCommand(DoubleSupplier voltage) {
    return runEnd(() -> {
      setVoltageImpl(voltage.getAsDouble());
    }, () -> {
      setVoltageImpl(0.0);
    }).withName(getName() + " VoltageControl");
  }

  public Command voltageIgnoringLimitsCommand(DoubleSupplier voltage) {
    return runEnd(() -> {
      setVoltageIgnoringLimitsImpl(voltage.getAsDouble());
    }, () -> {
      setVoltageIgnoringLimitsImpl(0.0);
    }).withName(getName() + " VoltageControl");
  }

  public Command velocitySetpointCommand(DoubleSupplier velocitySupplier) {
    return velocitySetpointCommand(velocitySupplier, 0);
  }

  public Command velocitySetpointCommand(DoubleSupplier velocitySupplier, int slot) {
    return runEnd(() -> {
      setVelocitySetpointImpl(velocitySupplier.getAsDouble(), slot);
    }, () -> {}).withName(getName() + " VelocityControl");
  }

  public Command setCoast() {
    return startEnd(() -> setNeutralModeImpl(NeutralModeValue.Coast), () -> setNeutralModeImpl(NeutralModeValue.Brake))
        .withName(getName() + "CoastMode").ignoringDisable(true);
  }

  public Command positionSetpointCommand(DoubleSupplier unitSupplier) {
    return runEnd(() -> {
      setPositionSetpointImpl(unitSupplier.getAsDouble());
    }, () -> {}).withName(getName() + " positionSetpointCommand");
  }

  public Command positionSetpointUntilOnTargetCommand(DoubleSupplier unitSupplier, DoubleSupplier epsilon) {
    return new ParallelDeadlineGroup(
        new WaitUntilCommand(
            () -> Util.epsilonEquals(unitSupplier.getAsDouble(), getPosition(), epsilon.getAsDouble())),
        positionSetpointCommand(unitSupplier));
  }

  public Command motionMagicSetpointCommand(DoubleSupplier unitSupplier, int slot) {
    return runEnd(() -> {
      setMotionMagicSetpointImpl(unitSupplier.getAsDouble(), slot);
    }, () -> {}).withName(getName() + " motionMagicSetpointCommand");
  }

  public Command motionMagicSetpointCommand(DoubleSupplier unitSupplier, Supplier<MotionMagicConfigs> configSupplier,
      int slot) {
    return runEnd(() -> {
      setMotionMagicSetpointImpl(unitSupplier.getAsDouble(), configSupplier.get(), slot);
    }, () -> {}).withName(getName() + " dynamicMotionMagicSetpointCommand");
  }

  public Command motionMagicSetpointCommand(DoubleSupplier unitSupplier, Supplier<MotionMagicConfigs> configSupplier,
      Supplier<Double> feedforwards, int slot) {
    return runEnd(() -> {
      setMotionMagicSetpointImpl(unitSupplier.getAsDouble(), configSupplier.get(), feedforwards.get(), slot);
    }, () -> {}).withName(getName() + " dynamicMotionMagicSetpointCommand");
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint, double tolerance, int slot) {
    return motionMagicSetpointCommand(() -> setpoint.getAsDouble(), slot)
        .until(() -> Util.epsilonEquals(getPosition(), setpoint.getAsDouble(), tolerance));
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint,
      Supplier<MotionMagicConfigs> configSupplier, double tolerance, int slot) {
    return motionMagicSetpointCommand(setpoint, configSupplier, slot)
        .until(() -> Util.epsilonEquals(getPosition(), setpoint.getAsDouble(), tolerance));
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint,
      Supplier<MotionMagicConfigs> configSupplier, Supplier<Double> feedforwards, double tolerance, int slot) {
    return motionMagicSetpointCommand(setpoint, configSupplier, feedforwards, slot)
        .until(() -> Util.epsilonEquals(getPosition(), setpoint.getAsDouble(), tolerance));
  }

  public Command motionMagicSetpointCommand(DoubleSupplier unitSupplier) {
    return motionMagicSetpointCommand(unitSupplier, 0);
  }

  public Command motionMagicSetpointCommand(DoubleSupplier unitSupplier, Supplier<MotionMagicConfigs> configSupplier) {
    return motionMagicSetpointCommand(unitSupplier, configSupplier, 0);
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint, double tolerance) {
    return motionMagicSetpointCommandBlocking(setpoint, tolerance, 0);
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint, double tolerance, Supplier<Integer> slot) {
    return motionMagicSetpointCommandBlocking(setpoint, tolerance, slot.get());
  }

  public Command motionMagicSetpointCommandBlocking(DoubleSupplier setpoint,
      Supplier<MotionMagicConfigs> configSupplier, double tolerance) {
    return motionMagicSetpointCommandBlocking(setpoint, configSupplier, tolerance, 0);
  }

  public Command setTorqueCurrentFOC(DoubleSupplier current) {
    return runEnd(() -> {
      setTorqueCurrentFOCImpl(current.getAsDouble());
    }, () -> {}).withName(getName() + " torqueCurrentFOCCommand");
  }

  public Command setTorqueCurrentFOCVelocity(DoubleSupplier velocity) {
    return run(() -> setTorqueCurrentFOCVelocityImpl(velocity.getAsDouble(), 0));
  }

  public Command setTorqueCurrentFOCVelocity(DoubleSupplier velocity, int slot) {
    return run(() -> setTorqueCurrentFOCVelocityImpl(velocity.getAsDouble(), slot));
  }

  /** Standard tuning keys relative to {@code /Tuning/<subsystem name>/}. */
  public String[] getStandardTunableKeys() {
    return new String[] {"kP", "kI", "kD", "kG", "kS", "kA", "kV", "velo", "accel", "jerk"};
  }

  /** Additional tuning values, each with its own fully qualified key. */
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {subsystemkP, subsystemkI, subsystemkD, subsystemkG, subsystemkS, subsystemkA,
        subsystemkV, subsystemVelo, subsystemAccel, subsystemJerk,};
  }
}
