package frc.robot.commands;

import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;

public class EitherUpdateCommand extends Command {

  private Runnable onTrue;
  private Runnable onFalse;
  private BooleanSupplier condition;

  public EitherUpdateCommand(
      Runnable onTrue, Runnable onFalse, BooleanSupplier condition, Subsystem... require) {
    this.onTrue = onTrue;
    this.onFalse = onFalse;
    this.condition = condition;
    this.addRequirements(require);
  }

  @Override
  public void execute() {
    if (condition.getAsBoolean()) {
      onTrue.run();
    } else {
      onFalse.run();
    }
  }
}
