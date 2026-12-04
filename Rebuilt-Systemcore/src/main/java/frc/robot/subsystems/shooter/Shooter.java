package frc.robot.subsystems.shooter;

import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.real.FlywheelSubsystem;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.RobotState;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.util.Units;

public class Shooter extends FlywheelSubsystem<FlywheelIO> {

  private boolean isShooting = false;
  // private Debouncer shooterDebouncer = new Debouncer(0.01);
  private boolean isPassing = false;

  private final LoggedTunableNumber shooterVoltageTunable =
      new LoggedTunableNumber(getName() + "/Voltage", 0.0);
  private final LoggedTunableNumber shooterVelocityTunable =
      new LoggedTunableNumber(getName() + "/Velocity (RPM)", 0.0);
  private final boolean voltageGainsValidated;
  private boolean voltageTestActive;
  private double commandedTestVolts;

  private boolean isPreSpinUp = ShooterConstants.isShooterPreSpinUp;
  private BooleanSupplier feeding = () -> false;

  public Shooter(FlywheelSubsystemConfig leadConfig, FlywheelIO leadIo, FlywheelIO[] followerIo) {

    this(leadConfig, leadIo, followerIo, ShooterConstants.VOLTAGE_GAINS_VALIDATED);
  }

  Shooter(
      FlywheelSubsystemConfig leadConfig,
      FlywheelIO leadIo,
      FlywheelIO[] followerIo,
      boolean voltageGainsValidated) {
    super(leadConfig, leadIo, followerIo);
    this.voltageGainsValidated = voltageGainsValidated;
    // The compile-time flag is the match enable. NO SPIN and tuning can still inhibit it.
    if (isPreSpinUp) {
      RobotState.spinUpDisabled = false;
    }

    setDefaultCommand(
        Commands.run(
            () -> {
              if (!isPreSpinUp
                  || RobotState.spinUpDisabled
                  || isTuning()
                  || hasTuningRestoreFailure()) {
                Logger.recordOutput(getName() + "PreSpinUp", false);
                stopShooter();
              } else {
                setShooterVelocity(() -> ShooterConstants.PRE_SHIFT_SPINUP_RadPS);
                Logger.recordOutput(getName() + "PreSpinUp", true);

              }
            },
            this));
  }

  @Override
  protected void onTuningStarted() {
    // Explicitly re-enable prespin after inspecting the tuning result.
    RobotState.spinUpDisabled = true;
  }

  @Override
  protected void onTuningFinished() {
    RobotState.spinUpDisabled = true;
  }

  @Override
  protected boolean allowTunableUpdates() {
    return voltageGainsValidated && super.allowTunableUpdates();
  }

  @AutoLogOutput(key = "Shooter/VoltageGainsValidated")
  public boolean hasValidatedVoltageGains() {
    return voltageGainsValidated;
  }

  public void setIsPassing(boolean isPassing) {
    this.isPassing = isPassing;
  }

  public boolean getIsPassing() {
    return this.isPassing;
  }

  /**
   * Forward feeder motion, from match feeding or a direct feed command. Prespin and reverse leave
   * the static term at zero.
   */
  public void setFeedingSupplier(BooleanSupplier feeding) {
    this.feeding = feeding == null ? () -> false : feeding;
  }

  /** Ordinary shooting, passing, LUT tuning, and prespin use torque-current FOC velocity. */
  public void setShooterVelocity(DoubleSupplier velocity) {
    double setpoint = velocity.getAsDouble();
    if (!voltageGainsValidated
        || isTuning()
        || hasTuningRestoreFailure()
        || !Double.isFinite(setpoint)) {
      stopShooter();
      return;
    }
    setTorqueCurrentFOCVelocityImpl(() -> setpoint, 0, feedingStaticFeedforwardAmps(setpoint));
  }

  private double feedingStaticFeedforwardAmps(double velocityRadPerSec) {
    if (!feeding.getAsBoolean() || velocityRadPerSec == 0.0) return 0.0;
    return Math.copySign(ShooterConstants.kFeedingStaticFeedforwardAmps, velocityRadPerSec);
  }

  public void stopShooter() {
    velocitySetpointUnits = 0;
    commandedTestVolts = 0;
    setVoltageOutputFOCOffImpl(0);
  }

  @AutoLogOutput(key = "Shooter/VoltageTest/Active")
  public boolean isVoltageTestActive() {
    return voltageTestActive;
  }

  @AutoLogOutput(key = "Shooter/VoltageTest/CommandedVolts")
  public double getCommandedTestVolts() {
    return commandedTestVolts;
  }

  /** Battery-side current for the entire shooter, including every follower. */
  @AutoLogOutput(key = "Shooter/TotalSupplyCurrentAmps")
  public double getTotalSupplyCurrentAmps() {
    double total = inputs.getCurrentSupply();
    for (var follower : followerInputs) total += follower.getCurrentSupply();
    return total;
  }

  @AutoLogOutput(key = "Shooter/velocitySetpoint")
  public double getVelocitySetpoint() {
    return getVelocitySetpointUnitsPerSecond();
  }

  @AutoLogOutput(key = "Shooter/velocitySetpointRPM")
  public double getVelocitySetpointRPM() {
    return Units.radiansPerSecondToRotationsPerMinute(getVelocitySetpointUnitsPerSecond());
  }

  @AutoLogOutput(key = "Shooter/isAtSetpoint")
  public boolean isAtSetpoint() {
    return voltageGainsValidated
        && !isTuning()
        && !hasTuningRestoreFailure()
        && Math.abs(getVelocitySetpointUnitsPerSecond()) > 0
        && Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity())
            < (isPassing
                ? (ShooterConstants.passingVelocitySetpointTolerance)
                : ShooterConstants.velocitySetpointTolerance);
  }

  private void setPreSpinUp(boolean isOn) {
    isPreSpinUp = isOn;
  }

  public boolean getPreSpinUp() {
    return this.isPreSpinUp;
  }

  public Command togglePreSpinUp() {
    return Commands.runOnce(() -> setPreSpinUp(!isPreSpinUp));
  }

  public Command defaultCommand() {
    return shooterSTOP().alongWith(Commands.run(() -> isShooting = false));
  }

  public Command shooterSTOP() {
    return run(this::stopShooter);
  }

  public Command shooterON() {
    return runEnd(
        () ->
            setShooterVelocity(
                () ->
                    Units.rotationsPerMinuteToRadiansPerSecond(
                        shooterVelocityTunable.getAsDouble())),
        this::stopShooter);
  }

  public Command shooterREV() {
    return runEnd(
        () ->
            setShooterVelocity(
                () ->
                    -Units.rotationsPerMinuteToRadiansPerSecond(
                        shooterVelocityTunable.getAsDouble())),
        this::stopShooter);
  }

  public Command shooterVoltageON() {
    return shooterVoltageTest(shooterVoltageTunable);
  }

  public Command shooterVoltageREV() {
    return shooterVoltageTest(shooterVoltageTunable.negate());
  }

  /** Direct voltage only: no velocity PID, feedforward, or auto-tuning session. */
  public Command shooterVoltageTest(DoubleSupplier voltage) {
    return run(() -> {
          double requested = voltage.getAsDouble();
          if (!Double.isFinite(requested) || isTuning() || hasTuningRestoreFailure()) {
            stopShooter();
            return;
          }
          velocitySetpointUnits = 0;
          commandedTestVolts =
              Math.clamp(
                  requested,
                  conf.fxConfig.Voltage.PeakReverseVoltage,
                  conf.fxConfig.Voltage.PeakForwardVoltage);
          setFlywheelVoltageOutput(commandedTestVolts);
        })
        .beforeStarting(
            () -> {
              RobotState.spinUpDisabled = true;
              isShooting = false;
              stopShooter();
              voltageTestActive = true;
            })
        .finallyDo(
            interrupted -> {
              stopShooter();
              voltageTestActive = false;
              RobotState.spinUpDisabled = true;
              isShooting = false;
            })
        .withName("Shooter Open Loop Voltage Test");
  }

  public void setShooting(boolean shooting) {
    isShooting = shooting;
  }

  public boolean getIsShooting() {
    return isShooting;
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {shooterVoltageTunable, shooterVelocityTunable};
  }
}
