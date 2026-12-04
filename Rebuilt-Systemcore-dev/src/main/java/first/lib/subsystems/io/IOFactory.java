package first.lib.subsystems.io;

import org.wpilib.framework.RobotBase;

import first.config.ConfigConstants;
import first.lib.subsystems.config.CanCoderConfig;
import first.lib.subsystems.config.CanRangeConfig;
import first.lib.subsystems.config.CandiConfig;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;
import first.lib.subsystems.io.base.CanCoderIO;
import first.lib.subsystems.io.base.CanRangeIO;
import first.lib.subsystems.io.base.CandiIO;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.subsystems.io.disabled.DisabledCanCoderIO;
import first.lib.subsystems.io.disabled.DisabledCanRangeIO;
import first.lib.subsystems.io.disabled.DisabledCandiIO;
import first.lib.subsystems.io.disabled.DisabledTalonFXIO;
import first.lib.subsystems.io.real.CanCoderIOHardware;
import first.lib.subsystems.io.real.CanRangeIOHardware;
import first.lib.subsystems.io.real.CandiIOHardware;
import first.lib.subsystems.io.real.TalonFXIO;
import first.lib.subsystems.io.simulation.SimCanCoderIO;
import first.lib.subsystems.io.simulation.SimCanRangeIO;
import first.lib.subsystems.io.simulation.SimCanRangeStateInput;
import first.lib.subsystems.io.simulation.SimCandiIO;
import first.lib.subsystems.io.simulation.SimTalonFXIO;
import first.lib.subsystems.io.simulation.SimTalonFXWithCancoder;
import first.lib.subsystems.io.simulation.SimCanCoderIO.SimCanCoderState;
import first.lib.subsystems.io.simulation.SimCandiIO.SimCandiState;
import first.lib.subsystems.util.CANDeviceId;

/** Contains basic functions that are used often. */
public class IOFactory {
  private static boolean canIdDisabled(CANDeviceId canDeviceId) {
    return ConfigConstants.ROBOT_CONFIG.isCANIDDisabled(canDeviceId.getDeviceNumber());
  }

  public static <T extends GenericMotorConfig> MotorIO motor(T config, boolean disabled) {
    if (disabled || canIdDisabled(config.talonCANID)) {
      return new DisabledTalonFXIO(config);
    }
    if (RobotBase.isSimulation()) {
      if (config.getParent() instanceof GenericSubsystemWithCanCoderConfig canCoderConfig) {
        return new SimTalonFXWithCancoder(config, canCoderConfig);
      }
      return new SimTalonFXIO(config);
    }
    return new TalonFXIO(config);
  }

  public static <T extends CanCoderConfig> CanCoderIO canCoder(T config, boolean disabled) {
    if (disabled || canIdDisabled(config.CANID)) {
      return new DisabledCanCoderIO(config);
    }
    if (RobotBase.isSimulation()) {
      return new SimCanCoderIO(config, () -> new SimCanCoderState());
    }
    return new CanCoderIOHardware(config);
  }

  public static CanCoderIO canCoder(GenericSubsystemWithCanCoderConfig config, boolean disabled, MotorIO motorIO) {
    if (disabled || canIdDisabled(config.canCoderConfig.CANID)) {
      return new DisabledCanCoderIO(config.canCoderConfig);
    }
    if (RobotBase.isSimulation() && motorIO instanceof SimTalonFXIO simMotorIO) {
      return new SimCanCoderIO(config.canCoderConfig, simMotorIO.getSupplierForCancoder(config));
    }
    return new CanCoderIOHardware(config.canCoderConfig);
  }

  public static <T extends CanRangeConfig> CanRangeIO canRange(T config, boolean disabled) {
    if (disabled || canIdDisabled(config.CANID)) {
      return new DisabledCanRangeIO(config);
    }
    if (RobotBase.isSimulation()) {
      return new SimCanRangeIO(config, () -> new SimCanRangeStateInput());
    }
    return new CanRangeIOHardware(config);
  }

  public static <T extends CandiConfig> CandiIO candi(T config, boolean disabled) {
    if (disabled || canIdDisabled(config.CANID)) {
      return new DisabledCandiIO(config);
    }
    if (RobotBase.isSimulation()) {
      return new SimCandiIO(config, () -> new SimCandiState());
    }
    return new CandiIOHardware(config);
  }
}
