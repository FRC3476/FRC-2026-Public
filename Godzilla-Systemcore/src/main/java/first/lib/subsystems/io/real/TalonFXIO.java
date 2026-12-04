package first.lib.subsystems.io.real;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.inputs.MotorInputs;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.subsystems.util.CANDeviceId;
import first.lib.util.CTREUtil;
import first.robot.Robot;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class TalonFXIO implements MotorIO {
  protected final TalonFX talon;
  protected final GenericMotorConfig config;

  protected final DutyCycleOut dutyCycleControl = new DutyCycleOut(0.0);
  private final VelocityVoltage velocityVoltageControl = new VelocityVoltage(0.0).withEnableFOC(true);
  private final VoltageOut voltageControl = new VoltageOut(0.0).withEnableFOC(true);
  private final VoltageOut voltageIgnoringLimitsControl = new VoltageOut(0.0).withIgnoreSoftwareLimits(true);
  private final PositionVoltage positionVoltageControl = new PositionVoltage(0.0);
  private final MotionMagicVoltage motionMagicPositionControl = new MotionMagicVoltage(0.0);
  private final DynamicMotionMagicVoltage dynamicMotionMagicVoltage = new DynamicMotionMagicVoltage(0.0, 0.0, 0.0);
  private final Follower followerControl = new Follower(0, MotorAlignmentValue.Aligned);
  private final TorqueCurrentFOC torqueCurrentFOC = new TorqueCurrentFOC(0.0);
  private final VelocityTorqueCurrentFOC velocityTorqueCurrentFOC = new VelocityTorqueCurrentFOC(0.0);

  private final StatusSignal<Angle> positionSignal;
  protected final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current> currentStatorSignal;
  private final StatusSignal<Current> currentSupplySignal;
  private final StatusSignal<Angle> rawRotorPositionSignal;
  private final StatusSignal<Double> closedLoopErrorSignal;
  private final StatusSignal<Double> closedLoopReferenceSlopeSignal;

  protected final BaseStatusSignal[] signals;

  public TalonFXIO(GenericMotorConfig config) {
    this(config, new TalonFX(config.talonCANID.getDeviceNumber(), config.talonCANID.getBus()));
  }

  protected TalonFXIO(GenericMotorConfig config, TalonFX talon) {
    this.config = config;
    this.talon = talon;

    // Current limits and ramp rates do not perform well in sim.
    if (Robot.isSimulation()) {
      this.config.fxConfig.CurrentLimits = new CurrentLimitsConfigs();
      this.config.fxConfig.ClosedLoopRamps = new ClosedLoopRampsConfigs();
      this.config.fxConfig.OpenLoopRamps = new OpenLoopRampsConfigs();
    }

    CTREUtil.applyConfiguration(talon, this.config.fxConfig);

    positionSignal = talon.getPosition();
    velocitySignal = talon.getVelocity();
    voltageSignal = talon.getMotorVoltage();
    currentStatorSignal = talon.getStatorCurrent();
    currentSupplySignal = talon.getSupplyCurrent();
    rawRotorPositionSignal = talon.getRotorPosition();
    closedLoopErrorSignal = talon.getClosedLoopError();
    closedLoopReferenceSlopeSignal = talon.getClosedLoopReferenceSlope();
    signals = new BaseStatusSignal[] {positionSignal, velocitySignal, voltageSignal, currentStatorSignal,
        currentSupplySignal, rawRotorPositionSignal, closedLoopErrorSignal, closedLoopReferenceSlopeSignal};

    CTREUtil.tryUntilOK(() -> BaseStatusSignal.setUpdateFrequencyForAll(this.config.kSignalUpdateHertz, signals),
        talon.getDeviceID());
    CTREUtil.tryUntilOK(() -> talon.optimizeBusUtilization(), talon.getDeviceID());
  }

  /** Expose status signals for centralized refresh. */
  @Override
  public BaseStatusSignal[] getStatusSignals() {
    return signals;
  }

  private double rotorToUnits(double rotor) {
    return (rotor * config.getUnitToRotorRatio()) + config.getUnitToRotorOffsetUnits();
  }

  private double rotorToUnitsRaw(double rotor) {
    return (rotor * config.getUnitToRotorRatio());
  }

  private double clampPosition(double units) {
    return unitsToRotor(Math.clamp(units, config.getMinPositionUnits(), config.getMaxPositionUnits()));
  }

  public double unitsToRotor(double units) {
    return (units - config.getUnitToRotorOffsetUnits()) / config.getUnitToRotorRatio();
  }

  public double unitsToRotorRaw(double units) {
    return (units) / config.getUnitToRotorRatio();
  }

  @Override
  public void readInputs(MotorInputs inputs) {
    // NOTE: refreshAll is now handled centrally by CTREStatusSignalManager to
    // allow a single refresh call per robot loop for all devices.
    inputs.setConnected(BaseStatusSignal.isAllGood(signals));
    inputs.setPosition(rotorToUnits(positionSignal.getValueAsDouble()));
    inputs.setVelocity(rotorToUnitsRaw(velocitySignal.getValueAsDouble()));
    inputs.setVolts(voltageSignal.getValueAsDouble());
    inputs.setCurrentStator(currentStatorSignal.getValueAsDouble());
    inputs.setCurrentSupply(currentSupplySignal.getValueAsDouble());
    inputs.setRotorPosition(rawRotorPositionSignal.getValueAsDouble());
    inputs.setClosedLoopError(closedLoopErrorSignal.getValueAsDouble());
    // The profile's planned velocity under MotionMagic, in the same units as the position signal.
    inputs.setReferenceVelocity(rotorToUnitsRaw(closedLoopReferenceSlopeSignal.getValueAsDouble()));
  }

  @Override
  public void setOpenLoopDutyCycle(double dutyCycle) {
    talon.setControl(dutyCycleControl.withOutput(dutyCycle));
  }

  @Override
  public void setPositionSetpoint(double units) {
    talon.setControl(positionVoltageControl.withPosition(clampPosition(units)));
  }

  @Override
  public void setMotionMagicConfig(MotionMagicConfigs config) {
    this.config.fxConfig.MotionMagic = config;
    CTREUtil.applyConfiguration(talon, this.config.fxConfig.MotionMagic);
  }

  @Override
  public void setMotionMagicSetpoint(double units, int slot) {
    talon.setControl(motionMagicPositionControl.withPosition(clampPosition(units)).withSlot(slot));
  }

  @Override
  public void setMotionMagicSetpoint(double units, double velocity, double acceleration, double jerk, int slot,
      double feedfowards) {
    talon.setControl(dynamicMotionMagicVoltage.withPosition(clampPosition(units)).withAcceleration(acceleration)
        .withJerk(jerk).withVelocity(velocity).withSlot(slot).withFeedForward(feedfowards));
  }

  @Override
  public void updatePIDFFMM(double kP, double kI, double kD, double kG, double kS, double kA, double kV, double velo,
      double accel, double jerk) {
    TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    if (CTREUtil.tryUntilOK(() -> talon.getConfigurator().refresh(motorConfig, 0.050),
        talon.getDeviceID()) != StatusCode.OK)
      return;
    motorConfig.Slot0.kP = kP;
    motorConfig.Slot0.kI = kI;
    motorConfig.Slot0.kD = kD;
    motorConfig.Slot0.kG = kG;
    motorConfig.Slot0.kS = kS;
    motorConfig.Slot0.kA = kA;
    motorConfig.Slot0.kV = kV;
    motorConfig.MotionMagic.MotionMagicCruiseVelocity = velo;
    motorConfig.MotionMagic.MotionMagicAcceleration = accel;
    motorConfig.MotionMagic.MotionMagicJerk = jerk;
    CTREUtil.tryUntilOK(() -> talon.getConfigurator().apply(motorConfig, 0.050), talon.getDeviceID());
  }

  @Override
  public void setNeutralMode(NeutralModeValue mode) {
    config.fxConfig.MotorOutput.NeutralMode = mode;
    CTREUtil.applyConfiguration(talon, config.fxConfig);
  }

  @Override
  public void setEnableSoftLimits(boolean fwd, boolean rev) {
    config.fxConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = fwd;
    config.fxConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = rev;
    CTREUtil.applyConfiguration(talon, config.fxConfig);
  }

  @Override
  public void setEnableHardLimits(boolean fwd, boolean rev) {
    config.fxConfig.HardwareLimitSwitch.ForwardLimitEnable = fwd;
    config.fxConfig.HardwareLimitSwitch.ReverseLimitEnable = rev;
    CTREUtil.applyConfiguration(talon, config.fxConfig.HardwareLimitSwitch);
  }

  @Override
  public void setEnableAutosetPositionValue(boolean fwd, boolean rev) {
    config.fxConfig.HardwareLimitSwitch.ForwardLimitAutosetPositionEnable = fwd;
    config.fxConfig.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = rev;
    config.fxConfig.HardwareLimitSwitch.ForwardLimitEnable = fwd;
    config.fxConfig.HardwareLimitSwitch.ReverseLimitEnable = rev;
    CTREUtil.applyConfiguration(talon, config.fxConfig.HardwareLimitSwitch);
  }

  @Override
  public void setVelocitySetpoint(double unitsPerSecond, int slot) {
    talon.setControl(velocityVoltageControl.withVelocity(unitsToRotorRaw(unitsPerSecond)).withSlot(slot));
  }

  @Override
  public void setCurrentPositionAsZero() {
    setCurrentPosition(0.0);
  }

  @Override
  public void setCurrentPosition(double positionUnits) {
    talon.setPosition(unitsToRotor(positionUnits));
  }

  @Override
  public void setVoltageOutput(double voltage) {
    talon.setControl(voltageControl.withOutput(voltage));
  }

  @Override
  public void setVoltageOutputIgnoringLimits(double voltage) {
    talon.setControl(voltageIgnoringLimitsControl.withOutput(voltage));
  }

  @Override
  public void follow(CANDeviceId masterId, boolean opposeMasterDirection) {
    CTREUtil.tryUntilOK(
        () -> talon.setControl(followerControl.withLeaderID(masterId.getDeviceNumber())
            .withMotorAlignment(opposeMasterDirection ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned)),
        this.config.talonCANID.getDeviceNumber());
  }

  @Override
  public void setTorqueCurrentFOC(double current) {
    talon.setControl(torqueCurrentFOC.withOutput(current));
  }

  @Override
  public void setTorqueCurrentFOCVelocity(double unitsPerSecond, int slot) {
    setTorqueCurrentFOCVelocity(unitsPerSecond, slot, 0.0);
  }

  @Override
  public void setTorqueCurrentFOCVelocity(double unitsPerSecond, int slot, double feedforwardAmps) {
    if (!Double.isFinite(feedforwardAmps))
      feedforwardAmps = 0.0;
    talon.setControl(velocityTorqueCurrentFOC.withVelocity(unitsToRotorRaw(unitsPerSecond)).withSlot(slot)
        .withFeedForward(feedforwardAmps));
  }

  @Override
  public void setVoltageConfig(VoltageConfigs inputConfig) {
    CTREUtil.applyConfigurationNonBlocking(talon, inputConfig);
  }

  @Override
  public void setStatorCurrentLimit(double currentAmps) {
    new Thread(() -> {
      TalonFXConfiguration motorConfig = new TalonFXConfiguration();
      if (CTREUtil.tryUntilOK(() -> talon.getConfigurator().refresh(motorConfig, 0.050),
          talon.getDeviceID()) != StatusCode.OK)
        return;
      motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      motorConfig.CurrentLimits.StatorCurrentLimit = currentAmps;
      CTREUtil.tryUntilOK(() -> talon.getConfigurator().apply(motorConfig, 0.050), talon.getDeviceID());
    });
  }

  @Override
  public void setSupplyCurrentLimit(double currentAmps) {
    new Thread(() -> {
      TalonFXConfiguration motorConfig = new TalonFXConfiguration();
      if (CTREUtil.tryUntilOK(() -> talon.getConfigurator().refresh(motorConfig, 0.050),
          talon.getDeviceID()) != StatusCode.OK)
        return;
      motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      motorConfig.CurrentLimits.SupplyCurrentLimit = currentAmps;
      CTREUtil.tryUntilOK(() -> talon.getConfigurator().apply(motorConfig, 0.050), talon.getDeviceID());
    });
  }
}
