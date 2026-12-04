package first.robot.subsystems.box;

import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.util.MathUtil;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.subsystems.box.BoxConstants.BoxState;

public class BoxManager extends StateMachine<BoxState> {
  private BoxState override = BoxState.NONE;
  private Box box;

  public BoxManager(RobotContainer container) {
    this(container.getBox());
  }

  private BoxManager(Box box) {
    super("BoxManager", BoxState.NONE, box);
    this.box = box;
  }

  @Override
  protected void updateState() {
    if (override != BoxState.NONE) {
      setState(override);
    }
    switch (getState()) {
      case NONE, STOWED, CLIMB -> {}
      case PUSHING_STOW -> {
        if (MathUtil.isNear(BoxConstants.STOW_POSITION_METERS, box.getPosition(),
            BoxConstants.POSITION_TOLERANCE_METERS)) {
          setState(BoxState.STOWED);
        }
      }
      case EXTEND -> {
        if (box.isStalled() && !MathUtil.isNear(BoxConstants.EXTENSION_POSITION_METERS, box.getPosition(),
            BoxConstants.POSITION_TOLERANCE_METERS)) {
          setState(BoxState.STOWED);
        }
      }
    }
  }

  public Command setPushingStow() {
    return setStateCommand(BoxState.PUSHING_STOW);
  }

  public Command setExtend() {
    return setStateCommand(BoxState.EXTEND);
  }

  public Command setClimb() {
    return setStateCommand(BoxState.CLIMB);
  }

  public void setBoxOverride(BoxState override) {
    this.override = override;
  }

  @AutoLogOutput(key = "BoxManager/Override State")
  public BoxState getBoxOverride() {
    return override;
  }

  public boolean isClimbed() {
    return getState() == BoxState.CLIMB;
  }

  public Command zeroBoxCommand() {
    return Commands
        .race(Commands.waitSeconds(BoxConstants.ZERO_DEADLINE_SECONDS),
            Commands.sequence(box.downIgnoringLimits().until(() -> box.isStalled()),
                Commands.runOnce(() -> box.setCurrentPosition(BoxConstants.ZERO_POSITION_METERS))))
        .withName("Zeroing BOX").andThen(setPushingStow());
  }
}
