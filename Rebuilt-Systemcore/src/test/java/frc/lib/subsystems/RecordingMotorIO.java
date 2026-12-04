package frc.lib.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.drivers.CANDeviceId;
import frc.lib.subsystems.disabled.DisabledMotorIO;
import frc.lib.subsystems.motorInputs.MotorInputs;
import java.util.ArrayList;
import java.util.List;

/** Hardware boundary fixture: captures requests and supplies independent sensor readings. */
public class RecordingMotorIO extends DisabledMotorIO {
  public record Request(String mode, double value, int slot) {}

  public final List<Request> requests = new ArrayList<>();
  public final List<Slot0Configs> gainUpdates = new ArrayList<>();
  public final List<CurrentLimitsConfigs> currentLimitUpdates = new ArrayList<>();
  public NeutralModeValue neutralMode;
  public double positionRad;
  public double velocityRadPerSec;
  public double voltage;
  public double statorCurrentAmps;
  public double supplyCurrentAmps;

  public Request lastRequest() {
    return requests.getLast();
  }

  @Override
  public void setVoltageOutput(double volts) {
    requests.add(new Request("Voltage", volts, -1));
  }

  @Override
  public void setOpenLoopDutyCycle(double dutyCycle) {
    requests.add(new Request("DutyCycle", dutyCycle, -1));
  }

  @Override
  public void setVelocitySetpoint(double radiansPerSecond, int slot) {
    requests.add(new Request("Velocity", radiansPerSecond, slot));
  }

  @Override
  public void setNeutralMode(NeutralModeValue mode) {
    neutralMode = mode;
  }

  @Override
  public void setSlot0Configs(Slot0Configs config) {
    gainUpdates.add(config.clone());
  }

  @Override
  public void setCurrentLimitsConfigs(CurrentLimitsConfigs config) {
    currentLimitUpdates.add(config.clone());
  }

  @Override
  public void follow(CANDeviceId masterId, boolean opposeMasterDirection) {
    throw new AssertionError("Independent roller motors must never enter follower mode");
  }

  @Override
  public void readInputs(MotorInputs inputs) {
    inputs.setPosition(positionRad);
    inputs.setVelocity(velocityRadPerSec);
    inputs.setVolts(voltage);
    inputs.setCurrentStator(statorCurrentAmps);
    inputs.setCurrentSupply(supplyCurrentAmps);
  }
}
