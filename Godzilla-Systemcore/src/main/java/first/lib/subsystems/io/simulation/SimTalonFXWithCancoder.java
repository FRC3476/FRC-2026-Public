package first.lib.subsystems.io.simulation;

import java.util.function.Supplier;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.config.GenericSubsystemConfig.GenericMotorConfig;

public class SimTalonFXWithCancoder extends SimTalonFXIO {
  GenericSubsystemWithCanCoderConfig canCoderConfig;

  public SimTalonFXWithCancoder(GenericMotorConfig config, GenericSubsystemWithCanCoderConfig canCoderConfig) {
    super(config,
        new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(config.motorType.getDCMotor(1),
            config.getMomentOfInertia(), 1.0 / canCoderConfig.ratioForSim), config.motorType.getDCMotor(1), 0.001,
            0.001));
    this.canCoderConfig = canCoderConfig;
  }

  // Overrides the base supplier, which treats rotor rotations as Talon (post-SensorToMechanism) rotations. Here
  // lastRotations is rotor rotations: ratioForSim (mechanism per rotor) / cancoderUnitsForSim (mechanism per CANcoder)
  // gives CANcoder rotations per rotor rotation.
  @Override
  public Supplier<SimCanCoderIO.SimCanCoderState> getSupplierForCancoder(GenericSubsystemWithCanCoderConfig c) {
    return () -> {
      var a = new SimCanCoderIO.SimCanCoderState();
      double ratio = this.canCoderConfig.ratioForSim / this.canCoderConfig.cancoderUnitsForSim;
      a.positionRotations = lastRotations.get() * ratio;
      a.velocityRotations = lastRPS.get() * ratio;
      return a;
    };
  }

  @Override
  protected double getSimRatio() {
    return canCoderConfig.ratioForSim;
  }
}
