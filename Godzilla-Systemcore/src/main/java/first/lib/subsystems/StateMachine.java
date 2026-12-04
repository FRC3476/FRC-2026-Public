package first.lib.subsystems;

import java.util.Arrays;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public abstract class StateMachine<S extends Enum<S>> extends VirtualSubsystem {
  private final String name;
  private final S defaultState;
  private S state;

  protected StateMachine(String name, S defaultState, Disablable... subsystems) {
    this.name = name;
    setDisabled(subsystems.length > 0 && Arrays.stream(subsystems).allMatch(Disablable::isDisabled));
    this.defaultState = defaultState;
    state = defaultState;
  }

  @Override
  public void periodic() {
    updateState();
    Logger.recordOutput(name + "/State", state);
  }

  @Override
  public void simulationPeriodic() {}

  protected abstract void updateState();

  public void setState(S state) {
    this.state = state;
  }

  public S getState() {
    return state;
  }

  public Command setStateCommand(S state) {
    return Commands.runOnce(() -> setState(state));
  }

  public Command setStateUntilCancelled(S state, S endState) {
    return Commands.startEnd(() -> setState(state), () -> setState(endState));
  }

  public Command setStateUntilCancelled(S state) {
    return setStateUntilCancelled(state, defaultState);
  }

  public Command setStateUntil(S state, S endState, BooleanSupplier condition) {
    return setStateUntilCancelled(state, endState).until(condition);
  }

  public Command setStateUntil(S state, BooleanSupplier condition) {
    return setStateUntil(state, defaultState, condition);
  }

  public Command setStateForTime(S state, S endState, double seconds) {
    return Commands.startEnd(() -> setState(state), () -> setState(endState)).withTimeout(seconds);
  }

  public Command setStateForTime(S state, double seconds) {
    return setStateForTime(state, defaultState, seconds);
  }
}
