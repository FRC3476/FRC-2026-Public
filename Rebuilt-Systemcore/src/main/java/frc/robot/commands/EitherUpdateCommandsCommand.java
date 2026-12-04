package frc.robot.commands;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;

public class EitherUpdateCommandsCommand extends Command {
  private Command onTrue;
  private Command onFalse;
  private boolean onTrueScheduled;
  private boolean onFalseScheduled;

  private BooleanSupplier condition;

  public EitherUpdateCommandsCommand(
      Command onTrue, Command onFalse, BooleanSupplier condition, Subsystem... require) {
    this.onTrue = onTrue;
    this.onFalse = onFalse;
    onTrueScheduled = false;
    onFalseScheduled = false;
    this.condition = condition;
    this.addRequirements(require);
  }

  public void initialize() {
    onTrueScheduled = false;
    onFalseScheduled = false;
    if (condition.getAsBoolean()) {
      CommandScheduler.getInstance().schedule(onTrue);
      onTrueScheduled = true;
    } else {
      CommandScheduler.getInstance().schedule(onFalse);
      onFalseScheduled = true;
    }
  }

  @Override
  public void execute() {
    Logger.recordOutput("EitherUpdateCommand" + "/Condition", condition.getAsBoolean());
    Logger.recordOutput("EitherUpdateCommand" + "/onTrueScheduled", onTrueScheduled);
    Logger.recordOutput("EitherUpdateCommand" + "/onFalseScheduled", onFalseScheduled);
    if (condition.getAsBoolean() && !onTrueScheduled) {
      CommandScheduler.getInstance().schedule(onTrue);
      onTrueScheduled = true;
      onFalseScheduled = false;
    } else if (!condition.getAsBoolean() && !onFalseScheduled) {
      CommandScheduler.getInstance().schedule(onFalse);
      onTrueScheduled = false;
      onFalseScheduled = true;
    }
  }

  @Override
  public void end(boolean interrupted) {
    if (onTrueScheduled) {
      onTrue.cancel();
    }
    if (onFalseScheduled) {
      onFalse.cancel();
    }
    onTrueScheduled = false;
    onFalseScheduled = false;
  }
}
