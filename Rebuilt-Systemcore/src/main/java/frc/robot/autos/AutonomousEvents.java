package frc.robot.autos;

import frc.lib.BLine.FollowPath;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.WrapperCommand;

/** Owns path events for a whole autonomous routine, including events spanning path segments. */
public final class AutonomousEvents {
  private final List<Command> events = new ArrayList<>();
  private final Runnable stopMechanisms;
  private boolean active;

  public AutonomousEvents(Runnable stopMechanisms) {
    this.stopMechanisms = stopMechanisms;
  }

  public void register(String key, Command command) {
    Command event =
        new WrapperCommand(command) {
          private boolean started;

          @Override
          public void initialize() {
            // A marker can be queued in the same scheduler iteration that finishes the auto.
            started = active;
            if (started) super.initialize();
          }

          @Override
          public void execute() {
            // Cancellation from another command's end() is deferred until after the run loop.
            if (started && active) super.execute();
          }

          @Override
          public boolean isFinished() {
            return !started || !active || super.isFinished();
          }

          @Override
          public void end(boolean interrupted) {
            if (started) super.end(interrupted || !active);
            started = false;
          }
        };
    events.add(event);
    FollowPath.registerEventTrigger(
        key,
        () -> {
          if (active) CommandScheduler.getInstance().schedule(event);
        });
  }

  /** Wrap each chooser option once; the returned command can be scheduled again in another auto. */
  public Command wrap(Command routine) {
    return new WrapperCommand(routine) {
      @Override
      public void initialize() {
        active = true;
        super.initialize();
      }

      @Override
      public void end(boolean interrupted) {
        try {
          super.end(interrupted);
        } finally {
          stop();
        }
      }
    };
  }

  public void stop() {
    active = false;
    for (Command event : events) event.cancel();
    // Instant marker commands may already have finished while leaving manager states latched.
    stopMechanisms.run();
  }
}
