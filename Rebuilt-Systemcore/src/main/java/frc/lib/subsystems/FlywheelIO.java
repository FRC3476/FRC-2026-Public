package frc.lib.subsystems;

import com.ctre.phoenix6.StatusSignal;
import frc.lib.drivers.CANDeviceId;
import org.wpilib.units.measure.AngularVelocity;

/**
 * MotorIO interface for hardware abstraction. Implementations may expose status signals so a
 * central refresher can update all signals once per robot loop.
 */
public interface FlywheelIO extends MotorIO {
  public StatusSignal<AngularVelocity> getVelocitySignal();

  /** Read-only preflight before any motor's settings change. Empty means ready. */
  default String checkTuningReadiness(FlywheelTuningMode mode) {
    return "Flywheel tuning is unsupported by this IO";
  }

  /**
   * Snapshot live settings and install temporary output limits. Voltage sessions preserve all
   * current configuration and ignore currentLimitAmps (NaN is allowed). Unsupported IO fails
   * closed.
   */
  default boolean beginTuning(
      FlywheelTuningMode mode,
      double currentLimitAmps,
      double voltageLimit,
      boolean collectSamples) {
    return false;
  }

  default void readTuningInputs(FlywheelTuningInputs inputs) {}

  /** Change only Slot0; gains use mechanism rotations and the session's output unit. */
  default boolean applyTuningGains(double kP, double kS, double kV) {
    return false;
  }

  default boolean commandTuningVelocity(double velocity) {
    return false;
  }

  /** Open-loop characterization voltage; commutation follows the active tuning mode. */
  default boolean commandTuningVoltage(double volts) {
    return false;
  }

  default boolean followForTuning(CANDeviceId leader, boolean opposed) {
    return false;
  }

  default boolean stopTuningMotor() {
    return false;
  }

  /** Restore every setting changed by beginTuning/applyTuningGains, even after partial failure. */
  default boolean endTuning() {
    return true;
  }
}
