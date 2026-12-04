package frc.lib.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.MotorOutputStatusValue;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig.FollowerConfig;
import java.util.Arrays;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class TalonFXFlywheelIO extends TalonFXIO implements FlywheelIO {
  private final StatusSignal<Current> torqueCurrent;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Voltage> supplyVoltage;
  private final StatusSignal<Voltage> motorVoltage;
  private final StatusSignal<Boolean> proLicensed;
  private final StatusSignal<Boolean> unlicensedFeatureInUse;
  private final StatusSignal<ControlModeValue> controlMode;
  private final StatusSignal<MotorOutputStatusValue> motorOutputStatus;
  private final StatusSignal<Temperature> deviceTemperature;
  private final StatusSignal<Boolean> statorCurrentLimitFault;
  private final StatusSignal<Boolean> supplyCurrentLimitFault;
  private final StatusSignal<Boolean> deviceTemperatureFault;
  private final StatusSignal<Boolean> processorTemperatureFault;
  private final BaseStatusSignal[] diagnosticSignals;
  private final VelocityTorqueCurrentFOC tuningVelocity = new VelocityTorqueCurrentFOC(0);
  private final VelocityVoltage tuningVelocityVoltage = new VelocityVoltage(0);
  private final VoltageOut tuningVoltage = new VoltageOut(0);
  private FlywheelTuningMode tuningMode = FlywheelTuningMode.TORQUE_CURRENT;
  private Slot0Configs originalSlot;
  private CurrentLimitsConfigs originalLimits;
  private TorqueCurrentConfigs originalTorque;
  private VoltageConfigs originalVoltage;
  private FlywheelTuningSampler sampler;
  private double originalVelocityFrequency = Double.NaN;
  private double originalMotorVoltageFrequency = Double.NaN;
  private boolean resetDuringTuning;
  private double tuningForwardLimit, tuningReverseLimit;
  private double tuningStatorLimit, tuningForwardVoltage, tuningReverseVoltage;

  public TalonFXFlywheelIO(FlywheelSubsystemConfig config) {
    super(config);
    torqueCurrent = talon.getTorqueCurrent();
    statorCurrent = talon.getStatorCurrent();
    supplyCurrent = talon.getSupplyCurrent();
    supplyVoltage = talon.getSupplyVoltage();
    motorVoltage = talon.getMotorVoltage();
    proLicensed = talon.getIsProLicensed();
    unlicensedFeatureInUse = talon.getFault_UnlicensedFeatureInUse();
    controlMode = talon.getControlMode();
    motorOutputStatus = talon.getMotorOutputStatus();
    deviceTemperature = talon.getDeviceTemp();
    statorCurrentLimitFault = talon.getFault_StatorCurrLimit();
    supplyCurrentLimitFault = talon.getFault_SupplyCurrLimit();
    deviceTemperatureFault = talon.getFault_DeviceTemp();
    processorTemperatureFault = talon.getFault_ProcTemp();
    diagnosticSignals = createDiagnosticSignals();
    configureTuningSignals();
  }

  public TalonFXFlywheelIO(FollowerConfig config) {
    super(config);
    torqueCurrent = talon.getTorqueCurrent();
    statorCurrent = talon.getStatorCurrent();
    supplyCurrent = talon.getSupplyCurrent();
    supplyVoltage = talon.getSupplyVoltage();
    motorVoltage = talon.getMotorVoltage();
    proLicensed = talon.getIsProLicensed();
    unlicensedFeatureInUse = talon.getFault_UnlicensedFeatureInUse();
    controlMode = talon.getControlMode();
    motorOutputStatus = talon.getMotorOutputStatus();
    deviceTemperature = talon.getDeviceTemp();
    statorCurrentLimitFault = talon.getFault_StatorCurrLimit();
    supplyCurrentLimitFault = talon.getFault_SupplyCurrLimit();
    deviceTemperatureFault = talon.getFault_DeviceTemp();
    processorTemperatureFault = talon.getFault_ProcTemp();
    diagnosticSignals = createDiagnosticSignals();
    configureTuningSignals();
  }

  private BaseStatusSignal[] createDiagnosticSignals() {
    return new BaseStatusSignal[] {
      controlMode,
      motorOutputStatus,
      deviceTemperature,
      statorCurrentLimitFault,
      supplyCurrentLimitFault,
      deviceTemperatureFault,
      processorTemperatureFault
    };
  }

  private void configureTuningSignals() {
    // Followers consume TorqueCurrent frames, not the leader's velocity frames. Set this
    // explicitly after the base constructor optimizes unspecified signals down to 4 Hz.
    torqueCurrent.setUpdateFrequency(Math.max(200, config.kSignalUpdateHertz));
    supplyVoltage.setUpdateFrequency(50);
    // IsProLicensed belongs to the version frame: observed cadence remains 4 Hz even
    // when requesting 50 Hz. Keep its freshness allowance separate from fast fault data.
    unlicensedFeatureInUse.setUpdateFrequency(50);
    // Diagnose enabled trials through the existing robot process. Fault/temperature signals
    // share frames with data already requested above; mode/output status use a modest rate.
    BaseStatusSignal.setUpdateFrequencyForAll(50, diagnosticSignals);
  }

  @Override
  public BaseStatusSignal[] getStatusSignals() {
    BaseStatusSignal[] all = Arrays.copyOf(signals, signals.length + 4 + diagnosticSignals.length);
    all[signals.length] = torqueCurrent;
    all[signals.length + 1] = supplyVoltage;
    all[signals.length + 2] = proLicensed;
    all[signals.length + 3] = unlicensedFeatureInUse;
    System.arraycopy(diagnosticSignals, 0, all, signals.length + 4, diagnosticSignals.length);
    return all;
  }

  @Override
  public StatusSignal<AngularVelocity> getVelocitySignal() {
    return velocitySignal;
  }

  @Override
  public String checkTuningReadiness(FlywheelTuningMode mode) {
    if (!mode.enableFOC) return "";
    // Require a new frame: a cached/default false cannot distinguish unlicensed from offline.
    // Device status can run at 4 Hz after bus optimization; allow one full frame period.
    var licensed = proLicensed.waitForUpdate(0.35);
    String device =
        "CAN " + config.talonCANID.getDeviceNumber() + " on " + config.talonCANID.getBusName();
    if (!licensed.getStatus().isOK()) {
      return device + ": could not verify Phoenix Pro license (" + licensed.getStatus() + ")";
    }
    if (!licensed.getValue()) {
      return device + ": Phoenix Pro license required for " + mode.name() + " tuning";
    }
    return "";
  }

  @Override
  public boolean beginTuning(
      FlywheelTuningMode mode,
      double currentLimitAmps,
      double voltageLimit,
      boolean collectSamples) {
    if (originalSlot != null) return false;
    if (mode == FlywheelTuningMode.TORQUE_CURRENT
        && (!Double.isFinite(currentLimitAmps) || currentLimitAmps <= 0)) return false;
    if (mode.isVoltage()
        && (!Double.isFinite(voltageLimit) || voltageLimit <= 0 || voltageLimit > 12)) return false;
    var slot = new Slot0Configs();
    var limits = new CurrentLimitsConfigs();
    var torque = new TorqueCurrentConfigs();
    var voltage = new VoltageConfigs();
    // Do not use an unverified default configuration if a refresh fails.
    if (!talon.getConfigurator().refresh(slot, 0.1).isOK()
        || !talon.getConfigurator().refresh(limits, 0.1).isOK()
        || !talon.getConfigurator().refresh(torque, 0.1).isOK()
        || !talon.getConfigurator().refresh(voltage, 0.1).isOK()) return false;
    originalSlot = slot;
    originalLimits = limits;
    originalTorque = torque;
    originalVoltage = voltage;
    tuningMode = mode;
    talon.hasResetOccurred();
    resetDuringTuning = false;

    var limited = limits.clone();
    var boundedTorque = torque.clone();
    // Voltage identification uses the robot's existing current configuration. The optional
    // current budget belongs only to the retained torque-current tuner.
    if (mode == FlywheelTuningMode.TORQUE_CURRENT) {
      limited.StatorCurrentLimit =
          limits.StatorCurrentLimitEnable
              ? Math.min(limits.StatorCurrentLimit, currentLimitAmps)
              : currentLimitAmps;
      limited.StatorCurrentLimitEnable = true;
      boundedTorque.PeakForwardTorqueCurrent =
          Math.min(torque.PeakForwardTorqueCurrent, currentLimitAmps);
      boundedTorque.PeakReverseTorqueCurrent =
          Math.max(torque.PeakReverseTorqueCurrent, -currentLimitAmps);
      if (!talon.getConfigurator().apply(limited, 0.1).isOK()
          || !talon.getConfigurator().apply(boundedTorque, 0.1).isOK()) return false;
    }
    tuningStatorLimit =
        limited.StatorCurrentLimitEnable ? limited.StatorCurrentLimit : Double.POSITIVE_INFINITY;
    var boundedVoltage = voltage.clone();
    if (mode.isVoltage()) {
      boundedVoltage.PeakForwardVoltage = Math.min(voltage.PeakForwardVoltage, voltageLimit);
      boundedVoltage.PeakReverseVoltage = Math.max(voltage.PeakReverseVoltage, -voltageLimit);
    }
    tuningForwardVoltage = boundedVoltage.PeakForwardVoltage;
    tuningReverseVoltage = -boundedVoltage.PeakReverseVoltage;
    tuningForwardLimit = Math.min(tuningStatorLimit, boundedTorque.PeakForwardTorqueCurrent);
    tuningReverseLimit = Math.min(tuningStatorLimit, -boundedTorque.PeakReverseTorqueCurrent);
    if (!talon.getConfigurator().apply(boundedVoltage, 0.1).isOK()) return false;
    if (!torqueCurrent.setUpdateFrequency(Math.max(1000, config.kSignalUpdateHertz), 0.1).isOK())
      return false;
    if (collectSamples) {
      originalVelocityFrequency = velocitySignal.getAppliedUpdateFrequency();
      originalMotorVoltageFrequency = motorVoltage.getAppliedUpdateFrequency();
      if (!velocitySignal.setUpdateFrequency(Math.max(1000, config.kSignalUpdateHertz), 0.1).isOK())
        return false;
      // Voltage followers consume MotorVoltage; its frame rate controls their response.
      if (!motorVoltage.setUpdateFrequency(Math.max(1000, config.kSignalUpdateHertz), 0.1).isOK())
        return false;
      sampler = new FlywheelTuningSampler(velocitySignal, config.unitToRotorRatio);
    }
    return true;
  }

  @Override
  public void readTuningInputs(FlywheelTuningInputs inputs) {
    inputs.controlMode = controlMode.getValue().name();
    inputs.motorOutputStatus = motorOutputStatus.getValue().name();
    inputs.deviceTemperatureCelsius = deviceTemperature.getValueAsDouble();
    inputs.statorCurrentLimitFault = statorCurrentLimitFault.getValue();
    inputs.supplyCurrentLimitFault = supplyCurrentLimitFault.getValue();
    inputs.deviceTemperatureFault = deviceTemperatureFault.getValue();
    inputs.processorTemperatureFault = processorTemperatureFault.getValue();
    inputs.diagnosticSignalAgeSeconds = 0;
    inputs.diagnosticSignalsVerified = Double.isFinite(inputs.deviceTemperatureCelsius);
    for (var signal : diagnosticSignals) {
      double age = signal.getTimestamp().getLatency();
      inputs.diagnosticSignalAgeSeconds = Math.max(inputs.diagnosticSignalAgeSeconds, age);
      inputs.diagnosticSignalsVerified &=
          signal.getStatus().isOK() && Double.isFinite(age) && age >= 0 && age <= 0.35;
    }
    inputs.proLicensed = proLicensed.getValue();
    inputs.proLicenseAgeSeconds = proLicensed.getTimestamp().getLatency();
    inputs.unlicensedFaultAgeSeconds = unlicensedFeatureInUse.getTimestamp().getLatency();
    inputs.proLicenseVerified =
        proLicensed.getStatus().isOK()
            && unlicensedFeatureInUse.getStatus().isOK()
            && isLicenseTelemetryFresh(
                inputs.proLicenseAgeSeconds, inputs.unlicensedFaultAgeSeconds);
    inputs.unlicensedFeatureInUse = unlicensedFeatureInUse.getValue();
    inputs.connected =
        BaseStatusSignal.isAllGood(
            velocitySignal,
            torqueCurrent,
            statorCurrent,
            supplyCurrent,
            supplyVoltage,
            motorVoltage);
    inputs.signalAgeSeconds =
        Math.max(
            Math.max(
                velocitySignal.getTimestamp().getLatency(),
                torqueCurrent.getTimestamp().getLatency()),
            Math.max(
                supplyVoltage.getTimestamp().getLatency(),
                Math.max(
                    supplyCurrent.getTimestamp().getLatency(),
                    motorVoltage.getTimestamp().getLatency())));
    inputs.velocity = velocitySignal.getValueAsDouble() * config.unitToRotorRatio;
    inputs.signalAgeSeconds =
        Math.max(inputs.signalAgeSeconds, statorCurrent.getTimestamp().getLatency());
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.statorLimitAmps = tuningStatorLimit;
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.torqueLimitAmps =
        inputs.torqueCurrentAmps >= 0 ? tuningForwardLimit : tuningReverseLimit;
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.supplyLimitAmps = Double.POSITIVE_INFINITY;
    if (originalLimits != null && originalLimits.SupplyCurrentLimitEnable) {
      inputs.supplyLimitAmps = originalLimits.SupplyCurrentLimit;
      if (originalLimits.SupplyCurrentLowerTime > 0) {
        inputs.supplyLimitAmps =
            Math.min(inputs.supplyLimitAmps, originalLimits.SupplyCurrentLowerLimit);
      }
    }
    inputs.supplyVoltage = supplyVoltage.getValueAsDouble();
    inputs.motorVoltage = motorVoltage.getValueAsDouble();
    inputs.voltageLimitVolts =
        inputs.motorVoltage >= 0 ? tuningForwardVoltage : tuningReverseVoltage;
    inputs.forwardVoltageLimitVolts = tuningForwardVoltage;
    inputs.reverseVoltageLimitVolts = tuningReverseVoltage;
    if (originalSlot != null) resetDuringTuning |= talon.hasResetOccurred();
    inputs.connected &= !resetDuringTuning;
    inputs.velocities = new double[0];
    inputs.timestamps = new double[0];
    inputs.sampleOverflow = false;
    if (sampler != null) sampler.drain(inputs);
  }

  static boolean isLicenseTelemetryFresh(double licenseAge, double faultAge) {
    // One 250 ms version-frame period plus 100 ms delivery/scheduler allowance.
    // The 50 Hz unlicensed-feature fault retains its tighter 100 ms bound.
    return Double.isFinite(licenseAge)
        && licenseAge >= 0
        && licenseAge <= 0.35
        && Double.isFinite(faultAge)
        && faultAge >= 0
        && faultAge <= 0.1;
  }

  @Override
  public boolean applyTuningGains(double kP, double kS, double kV) {
    if (originalSlot == null) return false;
    var slot = originalSlot.clone();
    slot.kP = kP;
    slot.kS = kS;
    slot.kV = kV;
    slot.kI = slot.kD = slot.kG = slot.kA = 0;
    return talon.getConfigurator().apply(slot, 0.1).isOK();
  }

  @Override
  public boolean commandTuningVelocity(double velocity) {
    if (originalSlot == null || !Double.isFinite(velocity)) return false;
    if (tuningMode.isVoltage()) {
      return talon
          .setControl(
              tuningVelocityVoltage
                  .withEnableFOC(tuningMode.enableFOC)
                  .withVelocity(unitsToRotorRaw(velocity))
                  .withSlot(0))
          .isOK();
    }
    return talon
        .setControl(tuningVelocity.withVelocity(unitsToRotorRaw(velocity)).withSlot(0))
        .isOK();
  }

  @Override
  public boolean commandTuningVoltage(double volts) {
    if (originalSlot == null
        || !tuningMode.isVoltage()
        || !Double.isFinite(volts)
        || volts > tuningForwardVoltage
        || volts < -tuningReverseVoltage) return false;
    return talon
        .setControl(tuningVoltage.withEnableFOC(tuningMode.enableFOC).withOutput(volts))
        .isOK();
  }

  @Override
  public boolean followForTuning(CANDeviceId leader, boolean opposed) {
    return talon
        .setControl(
            new Follower(
                leader.getDeviceNumber(),
                opposed ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned))
        .isOK();
  }

  @Override
  public boolean stopTuningMotor() {
    return talon.setControl(new NeutralOut()).isOK();
  }

  @Override
  public boolean endTuning() {
    if (sampler != null) {
      sampler.close();
      sampler = null;
    }
    if (originalSlot == null) return true;
    // Attempt every restore even if one fails. Retain snapshots for a subsequent retry.
    boolean restored = talon.getConfigurator().apply(originalSlot, 0.1).isOK();
    if (tuningMode == FlywheelTuningMode.TORQUE_CURRENT) {
      restored &= talon.getConfigurator().apply(originalLimits, 0.1).isOK();
      restored &= talon.getConfigurator().apply(originalTorque, 0.1).isOK();
    }
    restored &= talon.getConfigurator().apply(originalVoltage, 0.1).isOK();
    if (Double.isFinite(originalVelocityFrequency)) {
      restored &= velocitySignal.setUpdateFrequency(originalVelocityFrequency, 0.1).isOK();
    }
    if (Double.isFinite(originalMotorVoltageFrequency)) {
      restored &= motorVoltage.setUpdateFrequency(originalMotorVoltageFrequency, 0.1).isOK();
    }
    if (restored) {
      originalSlot = null;
      originalLimits = null;
      originalTorque = null;
      originalVoltage = null;
      originalVelocityFrequency = originalMotorVoltageFrequency = Double.NaN;
    }
    return restored;
  }
}
