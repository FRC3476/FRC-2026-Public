package first.lib.subsystems.io.real;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;

import first.lib.subsystems.config.CanCoderConfig;
import first.lib.subsystems.inputs.CanCoderInputs;
import first.lib.subsystems.io.base.CanCoderIO;
import first.lib.util.CTREUtil;
import first.lib.util.Util;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public class CanCoderIOHardware implements CanCoderIO {
  protected final CANcoder canCoder;
  protected CanCoderConfig config;

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final BaseStatusSignal[] signals;
  double goodValues = 0.0;

  public CanCoderIOHardware(CanCoderConfig config) {
    this(config, new CANcoder(config.CANID.getDeviceNumber(), config.CANID.getBus()));
  }

  protected CanCoderIOHardware(CanCoderConfig config, CANcoder canCoder) {
    this.config = config;
    this.canCoder = canCoder;

    CTREUtil.applyConfiguration(canCoder, this.config.config);

    positionSignal = canCoder.getAbsolutePosition();
    velocitySignal = canCoder.getVelocity();
    signals = new BaseStatusSignal[] {positionSignal, velocitySignal};

    BaseStatusSignal.setUpdateFrequencyForAll(100.0, signals);
  }

  /** Expose status signals for centralized refresh. */
  @Override
  public BaseStatusSignal[] getStatusSignals() {
    return signals;
  }

  @Override
  public void updateFrequency(double hz) {
    BaseStatusSignal.setUpdateFrequencyForAll(hz, signals);
  }

  @Override
  public void readInputs(CanCoderInputs inputs) {
    if (Double.isNaN(inputs.absolutePositionRotations)) {
      BaseStatusSignal.waitForAll(10.0, positionSignal, velocitySignal);
      goodValues++;
    }
    if (goodValues < 50)
      return;

    inputs.absolutePositionRotations = positionSignal.getValue().in(Rotations);
    inputs.velocityRotations = velocitySignal.getValue().in(RotationsPerSecond);
  }

  @Override
  public void setMagnetOffset(double offset) {
    MagnetSensorConfigs currentConfigs = new MagnetSensorConfigs();
    canCoder.getConfigurator().refresh(currentConfigs);
    canCoder.getConfigurator().apply(currentConfigs.withMagnetOffset(offset));
    Util.sleep(200);
  }

  @Override
  public void printAbsoluteRotations() {
    System.out.println(canCoder.getAbsolutePosition().getValueAsDouble());
  }

  @Override
  public double getAbsolutePositionSlow() {
    return canCoder.getAbsolutePosition().getValueAsDouble();
  }

  @Override
  public void setPosition(double position) {
    canCoder.setPosition(position);
  }
}
