package first.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.Trigger;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.SuperstructureState;

/**
 * The intake, its pivot and the feeder share one state. Each of them runs the command its state maps to (their default
 * StateCommands); this class only changes the state as the coral moves through.
 */
public class IntakeManager extends StateMachine<IntakeState> {
  private final RobotContainer container;
  private final IntakeRoller intakeRoller;
  private final Feeder feeder;

  public final Trigger intakeJamTrigger;

  public IntakeManager(RobotContainer container) {
    super("Intake", IntakeState.NONE, container.getIntakePivot(), container.getIntakeRoller(), container.getFeeder());
    this.container = container;
    this.intakeRoller = container.getIntakeRoller();
    this.feeder = container.getFeeder();
    intakeJamTrigger = new Trigger(this::checkForJam).debounce(IntakeConstants.DEJAM_DEBOUNCE_SECONDS);
  }

  /** The superstructure's current state (what RobotState.getSuperstructureState() reports this loop). */
  private SuperstructureState superstructureState() {
    return container.getSuperStructure().getCurrentState();
  }

  @Override
  protected void updateState() {
    CoralPosition coral = CoralStateTracker.getCurrentPosition();
    switch (getState()) {
      case NONE, STOW, REJECT_CORAL, SCORING, SCORING_PREP -> {}
      case INTAKE -> {
        if (coral == CoralPosition.AT_BACK_FEEDER && superstructureState().isHandoffState()) {
          setState(IntakeState.HAND_OFF);
        } else if (coral == CoralPosition.AT_BACK_FEEDER || coral == CoralPosition.STAGED_IN_END_EFFECTOR) {
          setState(IntakeState.IDLE);
        }
      }
      case HAND_OFF -> {
        if (coral == CoralPosition.STAGED_IN_END_EFFECTOR || coral == CoralPosition.AT_SECOND_END_EFFECTOR) {
          setState(IntakeState.IDLE);
        }
      }
      case REJECT_INTAKE_CORAL -> {
        if (coral == CoralPosition.AT_BACK_FEEDER && superstructureState().isHandoffState()) {
          setState(IntakeState.REJECT_INTAKE_CORAL_HANDOFF);
        } else if (coral == CoralPosition.AT_BACK_FEEDER || coral == CoralPosition.STAGED_IN_END_EFFECTOR) {
          setState(IntakeState.REJECT_INTAKE_CORAL_STAGED);
        }
      }
      case REJECT_INTAKE_CORAL_STAGED -> {
        if ((coral == CoralPosition.AT_BACK_FEEDER || coral == CoralPosition.AT_FRONT_FEEDER)
            && superstructureState().isHandoffState()) {
          setState(IntakeState.REJECT_INTAKE_CORAL_HANDOFF);
        }
      }
      case REJECT_INTAKE_CORAL_HANDOFF -> {
        if (coral == CoralPosition.STAGED_IN_END_EFFECTOR || coral == CoralPosition.AT_SECOND_END_EFFECTOR) {
          setState(IntakeState.REJECT_CORAL);
        }
      }
      case IDLE -> {
        if ((coral == CoralPosition.AT_BACK_FEEDER || coral == CoralPosition.AT_FRONT_FEEDER)
            && superstructureState().isHandoffState()) {
          setState(IntakeState.HAND_OFF);
        }
      }
      case JAM_DETECTED -> setState(IntakeState.IDLE);
    }
  }

  @Override
  public void periodicAfterScheduler() {
    Logger.recordOutput("Intake/JamDetected", intakeRoller.checkForJam());
    // after the scheduler, as before: the intake sensor is the last coral sensor updated each loop
    CoralStateTracker.updateIntake(intakeRoller.isCoralInIntake());
  }

  private boolean checkForJam() {
    return intakeRoller.checkForJam() || feeder.checkForJam();
  }

  public Command setIntakeStateCommand(IntakeState state) {
    return setStateCommand(state);
  }
}
