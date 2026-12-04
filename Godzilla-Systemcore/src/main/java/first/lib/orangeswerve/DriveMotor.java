package first.lib.orangeswerve;

import org.wpilib.math.system.DCMotor;

import first.lib.subsystems.util.TalonFXMotorType;

/**
 * Ground-force limits of one swerve drive motor, from WPILib's DC motor model.
 *
 * <p>
 * At wheel ground speed v the motor turns at w = v G / r, and its current is limited both by the stator current limit
 * and by back-EMF: I = (V - w / Kv) / R. The force the wheel can push along its rolling direction is Kt I G / r, so the
 * forward limit shrinks with speed and the braking limit grows. Use the FOC motor variant when the module runs FOC.
 *
 * <p>
 * Part of that force goes into spinning up the rotor: reflected through the gearbox it acts like an extra mass
 * {@code J G^2 / r^2} along the wheel, so the force left for the ground at wheel acceleration a is the limit minus
 * {@code reflectedMassKg() * a}.
 */
public final class DriveMotor {
  private final DCMotor motor;
  private final double gearRatio; // motor rotations per wheel rotation
  private final double wheelRadius;
  private final double currentLimit;
  private final double voltage;
  private final double reflectedMass;

  /**
   * @param motorType drive motor type (one motor per module)
   * @param gearRatio drive reduction, motor rotations per wheel rotation (CTRE's DriveMotorGearRatio)
   * @param wheelRadiusMeters wheel radius
   * @param statorCurrentLimitAmps drive stator current limit (CTRE's SlipCurrent if that is lower)
   * @param supplyVoltageVolts voltage available to the motor, e.g. 12 or a sagged battery estimate
   */
  public DriveMotor(TalonFXMotorType motorType, double gearRatio, double wheelRadiusMeters,
      double statorCurrentLimitAmps, double supplyVoltageVolts) {
    if (!(gearRatio > 0) || !(wheelRadiusMeters > 0) || !(statorCurrentLimitAmps > 0) || !(supplyVoltageVolts > 0)) {
      throw new IllegalArgumentException("gear ratio, wheel radius, current limit and voltage must be > 0");
    }
    this.motor = motorType.getDCMotor(1);
    this.gearRatio = gearRatio;
    this.wheelRadius = wheelRadiusMeters;
    this.currentLimit = statorCurrentLimitAmps;
    this.voltage = supplyVoltageVolts;
    this.reflectedMass = motorType.getRotorInertiaKgMetersSquared() * gearRatio * gearRatio
        / (wheelRadiusMeters * wheelRadiusMeters);
  }

  /** The rotor inertia reflected to the wheel's contact point, as a mass along the rolling direction. */
  public double reflectedMassKg() {
    return reflectedMass;
  }

  /**
   * Largest force the motor can push the wheel forward with (along its rolling direction) at the given signed wheel
   * ground speed. Never negative: past free speed the motor can still coast.
   */
  public double maxForceNewtons(double wheelSpeedMetersPerSecond) {
    double current = Math.min(currentLimit, motor.getCurrent(motorSpeed(wheelSpeedMetersPerSecond), voltage));
    return Math.max(0.0, forceFromCurrent(current));
  }

  /** Most negative (backward) force at the given signed wheel ground speed. Never positive. */
  public double minForceNewtons(double wheelSpeedMetersPerSecond) {
    double current = Math.max(-currentLimit, motor.getCurrent(motorSpeed(wheelSpeedMetersPerSecond), -voltage));
    return Math.min(0.0, forceFromCurrent(current));
  }

  private double motorSpeed(double wheelSpeed) {
    return wheelSpeed / wheelRadius * gearRatio; // rad/s
  }

  private double forceFromCurrent(double current) {
    return motor.getTorque(current) * gearRatio / wheelRadius;
  }
}
