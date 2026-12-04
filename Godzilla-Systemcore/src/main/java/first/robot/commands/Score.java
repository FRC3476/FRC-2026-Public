// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.commands;


import first.robot.subsystems.endeffector.EndEffectorConstants.ClawState;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.superstructure.CoralStateTracker;
import first.robot.subsystems.superstructure.CoralStateTracker.CoralPosition;
import first.robot.subsystems.superstructure.Superstructure;
import org.wpilib.command2.ConditionalCommand;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.WaitUntilCommand;

// NOTE: Consider using this command inline, rather than writing a subclass. For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class Score extends SequentialCommandGroup {
  /** Creates a new score. */
  public Score(
      Superstructure superstructure, Claw claw, RobotState robotState, RobotContainer container) {
    // Add your commands in the addCommands() call, e.g.
    addCommands(
        new WaitUntilCommand(() -> container.getDrive().isRobotStable()),
        new ConditionalCommand(
            container.getClawManager().setClawStateCommand(ClawState.SCORING_L1).asProxy(),
            container.getClawManager().setClawStateCommand(ClawState.SCORING).asProxy(),
            () -> robotState.isL1Mode()),
        new WaitUntilCommand(() -> CoralStateTracker.getCurrentPosition() == CoralPosition.NONE)
            .withTimeout(3),
        superstructure.setStateCommand(() -> robotState.getFadeawayState(), "Aim fade").asProxy(),
        container.getClawManager().setClawStateCommand(ClawState.IDLE).asProxy());
  }
}
