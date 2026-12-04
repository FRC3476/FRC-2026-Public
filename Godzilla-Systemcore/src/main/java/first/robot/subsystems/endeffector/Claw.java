package first.robot.subsystems.endeffector;

import java.util.Map;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import first.lib.subsystems.GenericSubsystemWithCanRanges;
import first.lib.subsystems.config.GenericSubsystemWithCanRangesConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.StateCommand;
import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;

public class Claw extends GenericSubsystemWithCanRanges<MotorIO> {

  private static final LoggedTunableNumber rollerVolts = new LoggedTunableNumber(
      "Claw/RollerVolts", 1.0); // It was already set to 1.0 and used in rollerFWD and rollerRVS
  private static final LoggedTunableNumber rollerIntakeCoralVolts = new LoggedTunableNumber(
      "Claw/RollerIntakeCoralVolts", EndEffectorConstants.ROLLER_INTAKE_CORAL_VOLTS);
  private static final LoggedTunableNumber rollerHoldingCoralVolts = new LoggedTunableNumber(
      "Claw/RollerHoldingCoralVolts", EndEffectorConstants.ROLLER_HOLDING_CORAL_VOLTS);
  private static final LoggedTunableNumber rollerScoringVolts = new LoggedTunableNumber("Claw/RollerScoringVolts",
      EndEffectorConstants.ROLLER_SCORING_VOLTS);
  private static final LoggedTunableNumber rollerScoringL1Volts = new LoggedTunableNumber(
      "Claw/RollerScoringL1Volts", EndEffectorConstants.ROLLER_SCORING_L1_VOLTS);
  private static final LoggedTunableNumber rollerScoringAlgaeVolts = new LoggedTunableNumber(
      "Claw/RollerScoringAlgaeVolts", EndEffectorConstants.ROLLER_SCORING_ALGAE_VOLTS);


  private boolean firstSensorTriggered;
  private boolean secondSensorTriggered;

  public Claw(RobotContainer container, GenericSubsystemWithCanRangesConfig config, boolean disabled) {
    super(config, disabled);
    setDefaultCommand(new StateCommand<>(ClawState.class,
        Map.ofEntries(
            Map.entry(ClawState.NONE, Commands.idle(this)),
            Map.entry(ClawState.IDLE, holdVolts(() -> 0.0)),
            Map.entry(ClawState.INTAKING_CORAL,
                holdVolts(() -> CoralStateTracker.getCurrentPosition() == CoralPosition.NONE ? 0.0
                    : rollerIntakeCoralVolts.get())),
            Map.entry(ClawState.HOLDING_CORAL, holdVolts(this::holdingCoralVolts)),
            Map.entry(ClawState.SCORING, holdVolts(rollerScoringVolts::get)),
            Map.entry(ClawState.SCORING_L1, holdVolts(rollerScoringL1Volts::get)),
            Map.entry(ClawState.SCORING_ALGAE, holdVolts(rollerScoringAlgaeVolts::get)),
            Map.entry(ClawState.ALGAE,
                run(() -> setTorqueCurrentFOCImpl(EndEffectorConstants.CLAW_HOLD_ALGAE_AMPS)))),
        () -> container.getClawManager().getState()).withName("Claw StateCommand"));
  }

  /** Voltage every loop; leaves the output in place when it ends. */
  private Command holdVolts(DoubleSupplier volts) {
    return run(() -> setVoltageImpl(volts.getAsDouble()));
  }

  /** Move the coral forward if it is at the first sensor, backward if at the second; nothing once staged. */
  private double holdingCoralVolts() {
    return switch (CoralStateTracker.getCurrentPosition()) {
      case AT_FIRST_END_EFFECTOR -> rollerHoldingCoralVolts.get();
      case AT_SECOND_END_EFFECTOR -> -rollerHoldingCoralVolts.get();
      default -> 0.0;
    };
  }

  @Override
  public void periodic() {
    super.periodic();
    firstSensorTriggered = isCoralAtFirstSensor();
    secondSensorTriggered = isCoralAtSecondSensor();
    RobotState.setHasAlgae(hasAlgae());
  }

  public boolean isFirstSensorTriggered() {
    return firstSensorTriggered;
  }

  public boolean isSecondSensorTriggered() {
    return secondSensorTriggered;
  }

  public void setRollerVoltage(double voltage) {
    setVoltageImpl(voltage);
  }

  public boolean isOK() {
    return isConnected(0) && isConnected(1);
  }

  public boolean isCoralInClaw() {
    CoralStateTracker.CoralPosition position = CoralStateTracker.getCurrentPosition();
    return position == CoralPosition.AT_FIRST_END_EFFECTOR || position == CoralPosition.AT_SECOND_END_EFFECTOR
        || position == CoralPosition.STAGED_IN_END_EFFECTOR;
  }

  public boolean isCoralAtFirstSensor() {
    return isTripped(0) && isConnected(0);
  }

  public boolean isCoralAtSecondSensor() {
    return isTripped(1) && isConnected(1);
  }

  public boolean hasAlgae() {
    return isMotorStalled(EndEffectorConstants.ROLLER_STALLED_CURRENT, EndEffectorConstants.ROLLER_STALLED_RAD_PER_SEC)
        && !isCoralInClaw();
  }

  public Command rollerFWD() {
    return voltageCommand(rollerVolts);
  }

  public Command rollerRVS() {
    return voltageCommand(() -> -rollerVolts.getAsDouble());
  }

  /** One-shot 0 V, so the subsystem's state-machine default command takes over again. */
  public Command rollerSTOP() {
    return Commands.runOnce(() -> setVoltageImpl(0.0), this).withName(getName() + " Stop");
  }

  public Command holdAlgae() {
    return setTorqueCurrentFOC(() -> EndEffectorConstants.CLAW_HOLD_ALGAE_AMPS);
  }
}
