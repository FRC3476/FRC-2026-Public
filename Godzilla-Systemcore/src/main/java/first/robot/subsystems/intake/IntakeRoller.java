package first.robot.subsystems.intake;

import java.util.Map;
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
import first.robot.subsystems.superstructure.CoralStateTracker;

public class IntakeRoller extends GenericSubsystemWithCanRanges<MotorIO> {
  private static final LoggedTunableNumber rollerIntakeVolts = new LoggedTunableNumber("Intake/RollerVolts", 12.0);
  private static final LoggedTunableNumber rollerRejectVolts = new LoggedTunableNumber("Intake/RollerRejectVolts",
      12.0); // Placeholder value

  public IntakeRoller(RobotContainer container, GenericSubsystemWithCanRangesConfig config, boolean disabled) {
    super(config, disabled);
    Command stop = holdVolts(() -> 0.0);
    Command reverse = holdVolts(() -> -rollerIntakeVolts.get());
    setDefaultCommand(new StateCommand<>(IntakeState.class,
        Map.ofEntries(
            Map.entry(IntakeState.NONE, Commands.idle(this)),
            Map.entry(IntakeState.STOW, stop),
            Map.entry(IntakeState.INTAKE, holdVolts(rollerIntakeVolts::get)),
            Map.entry(IntakeState.REJECT_CORAL, reverse),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL, reverse),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_STAGED, reverse),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_HANDOFF, reverse),
            Map.entry(IntakeState.HAND_OFF, stop),
            Map.entry(IntakeState.IDLE, stop),
            Map.entry(IntakeState.SCORING, stop),
            Map.entry(IntakeState.SCORING_PREP, stop),
            Map.entry(IntakeState.JAM_DETECTED, stop)),
        () -> container.getIntakeManager().getState()).withName("Intake Roller StateCommand"));
  }

  /** Voltage every loop; leaves the output in place when it ends. */
  private Command holdVolts(java.util.function.DoubleSupplier volts) {
    return run(() -> setVoltageImpl(volts.getAsDouble()));
  }

  public void setRollerVoltage(double voltage) {
    setVoltageImpl(voltage);
  }

  public boolean isCoralInIntake() {
    return isTripped(0) && isConnected(0);
  }

  public boolean checkForJam() {
    return isMotorStalled(IntakeConstants.ROLLER_STALLED_CURRENT_A, IntakeConstants.ROLLER_STALLED_RPS);
  }

  public void intakeFWD() {
    setRollerVoltage(rollerIntakeVolts.get());
  }

  public void intakeRVS() {
    setRollerVoltage(-rollerIntakeVolts.get());
  }

  public void intakeSTOP() {
    setRollerVoltage(0);
  }

  public Command intakeFWDCommand() {
    return voltageCommand(rollerIntakeVolts);
  }

  public Command intakeRVSCommand() {
    return voltageCommand(() -> -rollerIntakeVolts.get());
  }

  /** One-shot 0 V, so the subsystem's state-machine default command takes over again. */
  public Command intakeSTOPCommand() {
    return Commands.runOnce(() -> setVoltageImpl(0.0), this).withName(getName() + " Stop");
  }

  public Command rejectCoralCommand() {
    return voltageCommand(() -> -rollerRejectVolts.get());
  }

  public Trigger rejectCoralIntakeTrigger = new Trigger(() -> switch (CoralStateTracker.getCurrentPosition()) {
    case AT_FRONT_FEEDER, AT_BACK_FEEDER -> isCoralInIntake();
    default -> false;
  }).debounce(0.1);

  public Trigger rejectCoralIntakeAndFeederTrigger = new Trigger(
      () -> switch (CoralStateTracker.getCurrentPosition()) {
        case STAGED_IN_END_EFFECTOR, AT_FIRST_END_EFFECTOR, AT_SECOND_END_EFFECTOR -> isCoralInIntake();
        default -> false;
      }).debounce(0.1);
}
