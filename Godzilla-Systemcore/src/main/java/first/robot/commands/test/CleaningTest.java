package first.robot.commands.test;

import first.robot.subsystems.endeffector.Claw;
import first.robot.subsystems.feeder.Feeder;
import first.robot.subsystems.intake.IntakeRoller;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.ParallelCommandGroup;

public class CleaningTest extends ParallelCommandGroup {

  public CleaningTest(IntakeRoller intake, Claw claw, Feeder feeder) {
    addCommands(
        new InstantCommand(() -> claw.setRollerVoltage(1)),
        new InstantCommand(() -> intake.setRollerVoltage(1)),
        new InstantCommand(() -> feeder.setRollerVoltage(1)));
  }
}
