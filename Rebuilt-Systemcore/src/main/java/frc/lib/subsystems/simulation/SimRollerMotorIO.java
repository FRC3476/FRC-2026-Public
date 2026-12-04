package frc.lib.subsystems.simulation;

import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

/**
 * Independent roller motor simulation. The plant uses mechanism radians, while CTRE expects rotor
 * rotations. Mechanical reduction comes from feedback configuration, not the radians conversion.
 * This models each motor separately; it does not simulate torque sharing on a coupled shaft.
 */
public class SimRollerMotorIO extends SimTalonFXIO {
  public SimRollerMotorIO(ServoMotorSubsystemConfig config) {
    super(
        config,
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(
                config.motorType.getDCMotor(1), config.momentOfInertia, gearing(config)),
            config.motorType.getDCMotor(1)));
  }

  private static double gearing(ServoMotorSubsystemConfig config) {
    if (config.fxConfig.Feedback.FeedbackSensorSource != FeedbackSensorSourceValue.RotorSensor) {
      throw new IllegalArgumentException("Roller simulation requires integrated rotor feedback");
    }
    return 2 * Math.PI * config.fxConfig.Feedback.SensorToMechanismRatio / config.unitToRotorRatio;
  }

  @Override
  protected double getSimRatio() {
    return 1.0 / gearing(config);
  }
}
