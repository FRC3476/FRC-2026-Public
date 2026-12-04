package first.robot.subsystems.endeffector;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.SuperstructureState;

/** The claw's state. The claw runs the command its state maps to (its default StateCommand). */
public class ClawManager extends StateMachine<ClawState> {
  private final RobotContainer container;
  private final Claw claw;

  public ClawManager(RobotContainer container) {
    super("Claw", ClawState.NONE, container.getClaw());
    this.container = container;
    this.claw = container.getClaw();
  }

  @Override
  protected void updateState() {
    CoralPosition coral = CoralStateTracker.getCurrentPosition();
    switch (getState()) {
      case NONE, IDLE, HOLDING_CORAL, SCORING, SCORING_ALGAE -> {}
      case INTAKING_CORAL -> {
        if (coral == CoralPosition.AT_FIRST_END_EFFECTOR || coral == CoralPosition.AT_SECOND_END_EFFECTOR
            || coral == CoralPosition.STAGED_IN_END_EFFECTOR) {
          setState(ClawState.HOLDING_CORAL);
        }
      }
      case SCORING_L1 -> {
        if (coral == CoralPosition.NONE) {
          setState(ClawState.IDLE);
        }
      }
      case ALGAE -> {
        // the superstructure's target state (RobotState.getSuperstructureTargetState() this loop)
        if (container.getSuperStructure().getTargetState() == SuperstructureState.STOW) {
          setState(ClawState.IDLE);
        }
      }
    }
  }

  public ClawState getClawState() {
    return getState();
  }

  public boolean isClawScoring() {
    ClawState s = getState();
    return s == ClawState.SCORING || s == ClawState.SCORING_L1 || s == ClawState.SCORING_ALGAE;
  }

  /** Set the claw state; SCORING and SCORING_L1 only from an upright / L1 scoring superstructure state. */
  public Command setClawStateCommand(ClawState state) {
    return Commands.runOnce(() -> setState(state)).onlyIf(() -> {
      if (state == ClawState.SCORING && !RobotState.getSuperstructureState().isUprightScoringState()) {
        return false;
      }
      if (state == ClawState.SCORING_L1 && !RobotState.getSuperstructureState().isL1ScoringState()) {
        return false;
      }
      return true;
    });
  }

  public Trigger exhaustedCoral() {
    return new Trigger(() -> isClawScoring() && claw.isCoralInClaw() && !claw.isFirstSensorTriggered()
        && !claw.isSecondSensorTriggered());
  }
}
