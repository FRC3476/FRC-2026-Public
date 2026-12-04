package first.lib.subsystems.io.real;

import static org.wpilib.units.Units.Meters;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANrange;

import first.lib.subsystems.config.CanRangeConfig;
import first.lib.subsystems.inputs.CanRangeInputs;
import first.lib.subsystems.io.base.CanRangeIO;
import first.lib.util.CTREUtil;

import org.wpilib.units.measure.Distance;

public class CanRangeIOHardware implements CanRangeIO {
  protected final CANrange canRange;
  protected CanRangeConfig config;
  private final BaseStatusSignal[] signals;

  private StatusSignal<Boolean> trippedSignal;
  private StatusSignal<Distance> distanceSignal;

  public CanRangeIOHardware(CanRangeConfig config) {
    this(config, new CANrange(config.CANID.getDeviceNumber(), config.CANID.getBus()));
  }

  protected CanRangeIOHardware(CanRangeConfig config, CANrange canRange) {
    this.config = config;
    this.canRange = canRange;

    CTREUtil.applyConfiguration(canRange, this.config.config);

    trippedSignal = canRange.getIsDetected();
    distanceSignal = canRange.getDistance();
    signals = new BaseStatusSignal[] {trippedSignal, distanceSignal};

    BaseStatusSignal.setUpdateFrequencyForAll(100.0, signals);
  }

  /** Expose status signals for centralized refresh. */
  @Override
  public BaseStatusSignal[] getStatusSignals() {
    return signals;
  }

  @Override
  public void readInputs(CanRangeInputs inputs) {
    inputs.isTripped = trippedSignal.getValue();
    inputs.distanceMeters = distanceSignal.getValue().in(Meters);
    inputs.isConnected = canRange.isConnected();
  }

  @Override
  public void updateFrequency(double hz) {
    BaseStatusSignal.setUpdateFrequencyForAll(hz, signals);
  }

  @Override
  public String getName() {
    return config.name;
  }
}
