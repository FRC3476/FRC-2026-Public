package frc.lib.subsystems.real;

import com.ctre.phoenix6.StatusSignal;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.FlywheelTuningInputs;
import frc.lib.subsystems.FlywheelTuningInputsAutoLogged;
import frc.lib.subsystems.FlywheelTuningMode;
import java.util.Arrays;
import java.util.StringJoiner;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularVelocity;

/** A shared flywheel with one velocity controller and native followers. */
public class FlywheelSubsystem<U extends FlywheelIO> extends ServoMotorSubsystemWithFollowers<U> {
  protected final FlywheelSubsystemConfig flywheelConfig;
  private final FlywheelTuningInputsAutoLogged[] tuningInputs;
  private boolean tuning;
  private boolean tuningRestoreFailed;
  private String tuningSetupFailure = "";

  public FlywheelSubsystem(FlywheelSubsystemConfig config, U leaderIo, U[] followerIo) {
    super(config, leaderIo, followerIo);
    flywheelConfig = config;
    tuningInputs = new FlywheelTuningInputsAutoLogged[followerIo.length + 1];
    Arrays.setAll(tuningInputs, i -> new FlywheelTuningInputsAutoLogged());
  }

  @Override
  public void periodic() {
    super.periodic();
    io.readTuningInputs(tuningInputs[0]);
    Logger.processInputs(getName() + "/Tuning/Leader", tuningInputs[0]);
    for (int i = 0; i < followerIos.length; i++) {
      followerIos[i].readTuningInputs(tuningInputs[i + 1]);
      Logger.processInputs(getName() + "/Tuning/Follower" + i, tuningInputs[i + 1]);
    }
    Logger.recordOutput(
        getName() + "/velocityRPM", Units.radiansPerSecondToRotationsPerMinute(getVelocity()));
    Logger.recordOutput(getName() + "/smoothedVelocityRadiansPerSecond", getSmoothedVelocity());
    Logger.recordOutput(getName() + "/Tuning/RestoreFailed", tuningRestoreFailed);
  }

  @Override
  protected boolean allowTunableUpdates() {
    return !tuning && !tuningRestoreFailed;
  }

  /** Hook for a mechanism to inhibit automatic motion throughout and after tuning. */
  protected void onTuningStarted() {}

  protected void onTuningFinished() {}

  public FlywheelTuningMode getVoltageTuningMode() {
    return flywheelConfig.voltageFOCEnabled
        ? FlywheelTuningMode.VOLTAGE_FOC
        : FlywheelTuningMode.VOLTAGE;
  }

  /** Keep ordinary operation and characterization on the same voltage/FOC contract. */
  protected void setFlywheelVelocitySetpoint(double velocity) {
    if (flywheelConfig.voltageFOCEnabled) setVelocitySetpointImpl(velocity, 0);
    else setVelocitySetpointNOFOCImpl(velocity, 0);
  }

  protected void setFlywheelVoltageOutput(double volts) {
    if (flywheelConfig.voltageFOCEnabled) setVoltageImpl(volts);
    else setVoltageOutputFOCOffImpl(volts);
  }

  public boolean hasTuningRestoreFailure() {
    return tuningRestoreFailed;
  }

  public boolean beginTuning(double currentLimitAmps) {
    return beginTuning(FlywheelTuningMode.TORQUE_CURRENT, currentLimitAmps, 12);
  }

  public boolean beginTuning(
      FlywheelTuningMode mode, double currentLimitAmps, double voltageLimit) {
    onTuningStarted();
    tuningSetupFailure = "Could not snapshot/configure all motors or establish followers";
    if (tuning || tuningRestoreFailed) return false;
    tuning = true;
    if (!stopTuningMotors()) return false;
    var readinessFailures = new StringJoiner("; ");
    String leaderFailure = io.checkTuningReadiness(mode);
    if (!leaderFailure.isEmpty()) readinessFailures.add(leaderFailure);
    for (U follower : followerIos) {
      String followerFailure = follower.checkTuningReadiness(mode);
      if (!followerFailure.isEmpty()) readinessFailures.add(followerFailure);
    }
    // Check the entire torque-following group before configuring even the leader.
    if (readinessFailures.length() > 0) {
      tuningSetupFailure = readinessFailures.toString();
      return false;
    }
    if (!io.beginTuning(mode, currentLimitAmps, voltageLimit, true)) return false;
    for (U follower : followerIos) {
      // Voltage operating-point agreement needs distinct frames from every motor,
      // rather than comparing the high-rate leader against aliased scheduler readings.
      if (!follower.beginTuning(mode, currentLimitAmps, voltageLimit, mode.isVoltage()))
        return false;
    }
    return restoreFollowerRequests();
  }

  public String getTuningSetupFailure() {
    return tuningSetupFailure;
  }

  public boolean applyTuningGains(double kP, double kS, double kV) {
    return tuning && io.applyTuningGains(kP, kS, kV);
  }

  public boolean commandTuningVelocity(double velocity) {
    velocitySetpointUnits = velocity;
    return tuning && io.commandTuningVelocity(velocity);
  }

  public boolean commandTuningVoltage(double volts) {
    velocitySetpointUnits = 0;
    return tuning && io.commandTuningVoltage(volts);
  }

  public boolean stopTuningMotors() {
    velocitySetpointUnits = 0;
    boolean stopped = io.stopTuningMotor();
    for (U follower : followerIos) stopped &= follower.stopTuningMotor();
    return stopped;
  }

  /** Reestablish native following after a rejected trial has neutralized the whole group. */
  public boolean resumeTuningFollowers() {
    return tuning && restoreFollowerRequests();
  }

  /** Restores settings on every exit. Results are reported as candidates, never auto-installed. */
  public boolean finishTuning() {
    boolean restored = stopTuningMotors();
    // Try every motor even after a partial initialization or restore failure.
    restored &= io.endTuning();
    for (U follower : followerIos) restored &= follower.endTuning();
    if (restored) restored = restoreFollowerRequests();
    if (!restored) stopTuningMotors();
    tuningRestoreFailed = !restored;
    tuning = false;
    onTuningFinished();
    return restored;
  }

  private boolean restoreFollowerRequests() {
    boolean followed = true;
    for (int i = 0; i < followerIos.length; i++) {
      followed &=
          followerIos[i].followForTuning(leaderConfig.talonCANID, followerConfigs[i].inverted);
    }
    return followed;
  }

  public FlywheelTuningInputs[] getTuningInputs() {
    return tuningInputs;
  }

  public boolean isTuning() {
    return tuning;
  }

  @Override
  public double getVelocity() {
    return inputs.getVelocity();
  }

  public double[] getVelocityBuffer() {
    return tuningInputs[0].velocities;
  }

  /** Ordinary operation uses the actual velocity when high-rate tuning sampling is inactive. */
  public double getSmoothedVelocity() {
    return Arrays.stream(getVelocityBuffer()).average().orElseGet(this::getVelocity);
  }

  public double[] getTimestamps() {
    return tuningInputs[0].timestamps;
  }

  public StatusSignal<AngularVelocity> getVelocitySignal() {
    return io.getVelocitySignal();
  }

  public boolean isAtSetpoint() {
    return Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity())
        < flywheelConfig.velocitySetpointTolerance;
  }

  /** Ordinary ready-to-run speed tolerance, in mechanism units/sec. */
  public double getVelocitySetpointTolerance() {
    return flywheelConfig.velocitySetpointTolerance;
  }
}
