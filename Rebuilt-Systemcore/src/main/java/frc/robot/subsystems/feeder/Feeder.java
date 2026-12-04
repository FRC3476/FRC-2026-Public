package frc.robot.subsystems.feeder;

import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.real.FlywheelSubsystem;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.math.util.Units;

/** Mechanically linked feeder rollers with one voltage leader and one native follower. */
public class Feeder extends FlywheelSubsystem<FlywheelIO> {
  private final LoggedTunableNumber feederVoltageTunable =
      new LoggedTunableNumber(getName() + "/Voltage", 4);
  private final LoggedTunableNumber feederVelocityTunable =
      // A new key prevents a retained 2,750 RPM dashboard value from overriding the new default.
      new LoggedTunableNumber(getName() + "/Feed Velocity (RPM)", FeederConstants.FEED_RPM);
  private final boolean voltageGainsValidated;
  private boolean tuningReviewRequired;

  public Feeder(FlywheelSubsystemConfig leadConfig, FlywheelIO leadIO, FlywheelIO[] followerIo) {
    this(leadConfig, leadIO, followerIo, FeederConstants.VOLTAGE_GAINS_VALIDATED);
  }

  Feeder(
      FlywheelSubsystemConfig leadConfig,
      FlywheelIO leadIO,
      FlywheelIO[] followerIo,
      boolean voltageGainsValidated) {
    super(leadConfig, leadIO, followerIo);
    this.voltageGainsValidated = voltageGainsValidated;
    setDefaultCommand(feederSTOPCommand());
  }

  @Override
  protected void onTuningStarted() {
    // A default feeding state must not restart the mechanism when characterization ends.
    // Review/install gains and restart the program before ordinary velocity operation resumes.
    tuningReviewRequired = true;
  }

  @Override
  protected boolean allowTunableUpdates() {
    return hasValidatedVoltageGains() && super.allowTunableUpdates();
  }

  @AutoLogOutput(key = "Feeder/VoltageGainsValidated")
  public boolean hasValidatedVoltageGains() {
    return voltageGainsValidated && !tuningReviewRequired;
  }

  public void feederSTOP() {
    velocitySetpointUnits = 0;
    setVoltageOutputFOCOffImpl(0);
  }

  private void setFeederVelocity(double rpm) {
    if (!hasValidatedVoltageGains()
        || isTuning()
        || hasTuningRestoreFailure()
        || !Double.isFinite(rpm)) {
      feederSTOP();
      return;
    }
    setFlywheelVelocitySetpoint(Units.rotationsPerMinuteToRadiansPerSecond(rpm));
  }

  public void feederUP() {
    setFeederVelocity(feederVelocityTunable.getAsDouble());
  }

  public void feederDOWN() {
    setFeederVelocity(-feederVelocityTunable.getAsDouble());
  }

  @AutoLogOutput(key = "Feeder/velocitySetpoint")
  public double getVelocitySetpoint() {
    return getVelocitySetpointUnitsPerSecond();
  }

  @AutoLogOutput(key = "Feeder/isAtSetpoint")
  public boolean isAtSetpoint() {
    return hasValidatedVoltageGains()
        && !isTuning()
        && !hasTuningRestoreFailure()
        // Shooting readiness must not qualify during the startup reverse pulse.
        && getVelocitySetpointUnitsPerSecond() > 0
        && Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity())
            < FeederConstants.velocitySetpointTolerance;
  }

  public Command feederSTOPCommand() {
    return run(this::feederSTOP);
  }

  public Command feederUPCommand() {
    return runEnd(this::feederUP, this::feederSTOP);
  }

  public Command feederDOWNCommand() {
    return runEnd(this::feederDOWN, this::feederSTOP);
  }

  public Command feederUPVoltageCommand() {
    return runEnd(
        () -> setFlywheelVoltageOutput(feederVoltageTunable.getAsDouble()), this::feederSTOP);
  }

  public Command feederDOWNVoltageCommand() {
    return runEnd(
        () -> setFlywheelVoltageOutput(-feederVoltageTunable.getAsDouble()), this::feederSTOP);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {feederVoltageTunable, feederVelocityTunable};
  }
}
