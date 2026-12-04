package first.robot.subsystems.hopper;

import org.wpilib.command2.Command;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.subsystems.hopper.HopperConstants.HopperState;

public class HopperManager extends StateMachine<HopperState> {

  public HopperManager(RobotContainer container) {
    this(container.getHopper());
  }

  private HopperManager(Hopper hopper) {
    super("HopperManger", HopperState.IDLE, hopper);
  }

  @Override
  public void updateState() {}

  public Command runHopper() {
    return setStateUntilCancelled(HopperState.FEEDING);
  }

  public Command reverseHopper() {
    return setStateCommand(HopperState.REVERSE);
  }

  public Command reverseHopperFor(double seconds) {
    return setStateForTime(HopperState.REVERSE, seconds);
  }

  public Command stopHopper() {
    return setStateCommand(HopperState.IDLE);
  }
}
