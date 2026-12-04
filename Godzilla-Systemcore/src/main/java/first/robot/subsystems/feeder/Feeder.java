package first.robot.subsystems.feeder;

import java.util.Map;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;

import first.lib.subsystems.GenericSubsystemWithCanRanges;
import first.lib.subsystems.config.GenericSubsystemWithCanRangesConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

public class Feeder extends GenericSubsystemWithCanRanges<MotorIO> {
  private static final LoggedTunableNumber feederVolts = new LoggedTunableNumber("Feeder/RollerVolts", 12.0);

  public Feeder(RobotContainer container, GenericSubsystemWithCanRangesConfig config, boolean disabled) {
    super(config, disabled);
    Command hold = Commands.idle(this);
    Command stop = holdVolts(() -> FeederConstants.FEEDER_STOP_VOLTS);
    Command in = holdVolts(() -> FeederConstants.FEEDER_IN_VOLTS);
    setDefaultCommand(new StateCommand<>(IntakeState.class,
        Map.ofEntries(
            Map.entry(IntakeState.NONE, hold),
            Map.entry(IntakeState.STOW, stop),
            Map.entry(IntakeState.INTAKE, in),
            Map.entry(IntakeState.REJECT_CORAL, holdVolts(() -> FeederConstants.FEEDER_OUT_VOLTS)),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL, hold),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_STAGED, holdVolts(() -> 0.0)),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_HANDOFF, in),
            Map.entry(IntakeState.HAND_OFF, in),
            Map.entry(IntakeState.IDLE, stop),
            Map.entry(IntakeState.SCORING, stop),
            Map.entry(IntakeState.SCORING_PREP, stop),
            Map.entry(IntakeState.JAM_DETECTED, stop)),
        () -> container.getIntakeManager().getState()).withName("Feeder StateCommand"));
  }

  /** Voltage every loop; leaves the output in place when it ends. */
  private Command holdVolts(DoubleSupplier volts) {
    return run(() -> setVoltageImpl(volts.getAsDouble()));
  }

  @Override
  public void periodic() {
    super.periodic();
    Logger.recordOutput("Feeder/JamDetected", checkForJam());
  }

  public Command feederFWD() {
    return voltageCommand(feederVolts);
  }

  public Command feederRVS() {
    return voltageCommand(() -> -feederVolts.get());
  }

  /** One-shot 0 V, so the subsystem's state-machine default command takes over again. */
  public Command feederSTOP() {
    return Commands.runOnce(() -> setVoltageImpl(0.0), this).withName(getName() + " Stop");
  }

  /** The back CANrange (canRange 0). */
  public boolean isCoralInFeeder() {
    return isTripped(0) && isConnected(0);
  }

  /** The front CANrange (canRange 1). */
  public boolean isCoralInFrontFeeder() {
    return isTripped(1) && isConnected(1);
  }

  public void setRollerVoltage(double voltage) {
    setVoltageImpl(voltage);
  }

  public Command dejamFeeder() {
    return Commands.sequence(feederRVS(), Commands.waitSeconds(FeederConstants.DEJAM_DURATION_SECONDS), feederSTOP());
  }

  public boolean checkForJam() {
    return isMotorStalled(FeederConstants.STALLED_CURRENT, FeederConstants.STALLED_RPS);
  }

  public Trigger dejamTrigger = new Trigger(() -> checkForJam()).debounce(FeederConstants.DEJAM_DEBOUNCE_SECONDS);
}
