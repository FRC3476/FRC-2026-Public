package frc.robot.subsystems.shooter;

import frc.lib.subsystems.TalonFXMotorType;
import org.wpilib.math.system.DCMotor;

/**
 * Physical simulation models for the same four-motor, 1:1 assembly. Inertia is an inherited
 * estimate, not an identified value. These predictions are not calibrated controller gains.
 */
public record ShooterModel(TalonFXMotorType motorType, int motorCount, double momentOfInertia) {
  public static final ShooterModel NON_FOC =
      new ShooterModel(TalonFXMotorType.KRAKEN_X44, 4, 0.0027233);
  public static final ShooterModel FOC =
      new ShooterModel(TalonFXMotorType.KRAKEN_X44_FOC, 4, 0.0027233);

  public DCMotor motors() {
    return motorType.getDCMotor(motorCount);
  }

  /** Back-EMF only, excluding speed-dependent mechanical drag; V/(mechanism rev/s) at 1:1. */
  public double backEmfVoltsPerRps() {
    return 2 * Math.PI / motors().Kv;
  }

  /** Ideal 1:1 acceleration coefficient, V/(mechanism rev/s^2), using the provisional inertia. */
  public double accelerationVoltsPerRpsSquared() {
    // WPILib's aggregate model already divides resistance by the number of motors.
    return 2 * Math.PI * momentOfInertia * motors().R / motors().Kt;
  }
}
