package first.robot.commands;

import java.util.EnumSet;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;

public class StateCommand<S extends Enum<S>> extends Command {
  private final Map<S, Command> commandMap;
  private final Supplier<S> stateSupplier;

  private Command activeCommand;
  private S activeState;

  public StateCommand(Class<S> stateClass, Map<S, Command> commandMap, Supplier<S> stateSupplier,
      Subsystem... requirements) {
    EnumSet<S> missing = EnumSet.allOf(stateClass);
    missing.removeAll(commandMap.keySet());
    if (!missing.isEmpty()) {
      throw new IllegalArgumentException("StateCommand missing commands for states: " + missing);
    }
    this.commandMap = Map.copyOf(commandMap);
    this.stateSupplier = stateSupplier;
    // HashSet for deduping commands that appear multiple times in the map
    CommandScheduler.getInstance()
        .registerComposedCommands(new LinkedHashSet<>(this.commandMap.values()).toArray(new Command[0]));

    for (Command c : this.commandMap.values()) {
      addRequirements(c.getRequirements());
    }
    addRequirements(requirements);
  }

  @Override
  public void initialize() {
    switchTo(stateSupplier.get());
  }

  @Override
  public void execute() {
    S state = stateSupplier.get();
    if (state != activeState) {
      switchTo(state);
    }
    activeCommand.execute();
  }

  @Override
  public void end(boolean interrupted) {
    if (activeCommand != null) {
      activeCommand.end(interrupted);
      activeCommand = null;
      activeState = null;
    }
  }

  @Override
  public boolean runsWhenDisabled() {
    return commandMap.values().stream().allMatch(Command::runsWhenDisabled);
  }

  private void switchTo(S state) {
    Command next = commandMap.get(state);
    if (next == null) {
      throw new IllegalStateException("No command mapped for state " + state);
    }
    if (activeCommand != null) {
      activeCommand.end(true);
    }
    activeCommand = next;
    activeState = state;
    activeCommand.initialize();
  }
}
