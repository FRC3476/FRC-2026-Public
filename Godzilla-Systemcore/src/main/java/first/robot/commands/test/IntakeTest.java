package first.robot.commands.test;

import first.robot.subsystems.intake.IntakePivot;
import first.robot.subsystems.intake.IntakeRoller;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.WaitCommand;

public class IntakeTest extends SequentialCommandGroup {
  /** Creates a new IntakeTest. */
  public IntakeTest(IntakeRoller intake, IntakePivot intakePivot) {
    addCommands(
        intake.intakeFWDCommand(),
        new WaitCommand(2.0),
        intake.intakeSTOPCommand(),
        new WaitCommand(0.5),
        intake.intakeRVSCommand(),
        new WaitCommand(2.0),
        intake.intakeSTOPCommand(),
        new WaitCommand(0.5),
        intakePivot.setPivotDownCommand(),
        new WaitCommand(1.0));
  }
}
