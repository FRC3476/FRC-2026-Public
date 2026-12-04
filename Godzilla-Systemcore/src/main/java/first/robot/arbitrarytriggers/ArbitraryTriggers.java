package first.robot.arbitrarytriggers;

import first.robot.subsystems.endeffector.ClawManager;

import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.commands.Rumble;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.intake.IntakeManager;
import first.robot.subsystems.intake.IntakeRoller;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.Superstructure;
import first.robot.subsystems.superstructure.SuperstructureState;
import java.util.Set;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.WaitCommand;
import org.wpilib.command2.button.CommandNiDsXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID.RumbleType;

public class ArbitraryTriggers {
  private final RobotContainer container;
  private final Superstructure superstructure;
  private final IntakeManager intakeManager;
  private final IntakeRoller intakeRoller;
  private final Claw claw;
  private final ClawManager clawManager;
  private final CommandNiDsXboxController controller;
  private final RobotState robotState;
  private final Elevator elevator;

  public ArbitraryTriggers(
      RobotContainer container, CommandNiDsXboxController controller, RobotState robotState) {
    this.container = container;
    this.controller = controller;
    this.robotState = robotState;
    superstructure = container.getSuperStructure();
    intakeManager = container.getIntakeManager();
    intakeRoller = container.getIntakeRoller();
    claw = container.getClaw();
    clawManager = container.getClawManager();
    elevator = container.getElevator();
    configureTriggers();
  }

  private void configureTriggers() {
    // feeder.dejamTrigger.onTrue(intake.dejamFeeder());
    elevator.elevatorObjectTrigger.onTrue(elevator.dejamElevator());

    // recommended but untested
    clawManager.exhaustedCoral()
        .debounce(0.1)
        .onTrue(Commands.runOnce(() -> CoralStateTracker.forceSet(CoralPosition.NONE)));

    Trigger exhaustedAlgaeTrigger = new Trigger(() -> clawManager.getClawState() == ClawState.SCORING_ALGAE
        && !RobotState
            .hasAlgae());

    exhaustedAlgaeTrigger
        .debounce(0.5)
        .onTrue(
            Commands.either(
                clawManager.setClawStateCommand(ClawState.INTAKING_CORAL),
                clawManager.setClawStateCommand(ClawState.IDLE),
                () -> CoralStateTracker.hasCoral()));

    Trigger autoPreScoreTrigger = new Trigger(
        () -> CoralStateTracker.getCurrentPosition() == CoralPosition.STAGED_IN_END_EFFECTOR
            && RobotState.getSuperstructureState() == SuperstructureState.STOW
            && RobotState.getSuperstructureTargetState() == SuperstructureState.STOW);

    autoPreScoreTrigger
        .debounce(0.25)
        .onTrue(
            Commands.defer(
                () -> {
                  switch (robotState.getStoredScorePosition().getCoralScoreLevel()) {
                    case L1:
                      return superstructure
                          .setStateCommand(SuperstructureState.L1_AIM, "PRE_SCORE_L1")
                          .asProxy();
                    case L2:
                      return superstructure
                          .setStateCommand(SuperstructureState.L2_AIM, "PRE_SCORE_L2")
                          .asProxy();
                    case L3:
                      return superstructure
                          .setStateCommand(SuperstructureState.L3_AIM, "PRE_SCORE_L3")
                          .asProxy();
                    case L4:
                      return superstructure
                          .setStateCommand(SuperstructureState.L4_PRESCORE, "PRE_SCORE_L4")
                          .asProxy();
                    default:
                      return Commands.none();
                  }
                },
                Set.of()));

    //
    Trigger autoStowAlgaeTrigger = new Trigger(
        () -> RobotState.hasAlgae()
            && RobotState.getSuperstructureState() == SuperstructureState.INTAKE_ALGAE_GROUND);

    autoStowAlgaeTrigger
        .debounce(0.2)
        .onTrue(superstructure.setStateCommand(SuperstructureState.STOW_ALGAE, "Auto Stow Algae"));

    Trigger hasAlgaeHaptics = new Trigger(() -> RobotState.hasAlgae());
    Trigger hasCoralHaptics = new Trigger(
        () -> CoralStateTracker.getCurrentPosition() == CoralPosition.STAGED_IN_END_EFFECTOR);

    hasAlgaeHaptics.onTrue(
        new Rumble(controller, 0.5, 0.5, RumbleType.LEFT_RUMBLE)
            .alongWith(new Rumble(controller, 0.5, 0.5, RumbleType.RIGHT_RUMBLE)));

    hasAlgaeHaptics.onFalse(
        Commands.runOnce(
            () -> {
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
            }));

    hasCoralHaptics.onTrue(
        new Rumble(controller, 0.5, 0.5, RumbleType.LEFT_RUMBLE)
            .alongWith(new Rumble(controller, 0.5, 0.5, RumbleType.RIGHT_RUMBLE)));

    hasCoralHaptics.onFalse(
        Commands.runOnce(
            () -> {
              controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
              controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
            }));

    Command dejamCommand = intakeManager
        .setIntakeStateCommand(IntakeState.REJECT_CORAL)
        .asProxy()
        .andThen(new WaitCommand(0.1)) // PREVIOUSLY 0.2
        .andThen(intakeManager.setIntakeStateCommand(IntakeState.INTAKE).asProxy());

    Command intakeDejamCommand = intakeManager
        .setIntakeStateCommand(IntakeState.IDLE)
        .asProxy()
        .andThen(new WaitCommand(0.1)) // PREVIOUSLY 0.2
        .andThen(intakeManager.setIntakeStateCommand(IntakeState.INTAKE).asProxy());

    CoralStateTracker.isStuckAtFrontFeederTrigger().onTrue(dejamCommand);

    CoralStateTracker.isStuckAtIntakeTrigger().onTrue(intakeDejamCommand);

    intakeRoller.rejectCoralIntakeTrigger.onTrue(
        intakeManager.setIntakeStateCommand(IntakeState.REJECT_INTAKE_CORAL));

    intakeRoller.rejectCoralIntakeTrigger.onFalse(
        intakeManager.setIntakeStateCommand(IntakeState.IDLE));

    intakeRoller.rejectCoralIntakeAndFeederTrigger.onTrue(
        intakeManager.setIntakeStateCommand(IntakeState.REJECT_CORAL));
    intakeRoller.rejectCoralIntakeAndFeederTrigger.onFalse(
        intakeManager.setIntakeStateCommand(IntakeState.IDLE));
  }
}
