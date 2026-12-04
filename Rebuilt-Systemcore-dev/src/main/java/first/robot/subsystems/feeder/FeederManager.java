package first.robot.subsystems.feeder;

import org.wpilib.command2.Command;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.subsystems.feeder.FeederConstants.FeederState;

public class FeederManager extends StateMachine<FeederState> {
  private final RobotContainer container;

  public FeederManager(RobotContainer container) {
    this(container, container.getFeeder());
  }

  private FeederManager(RobotContainer container, Feeder feeder) {
    super("FeederManager", FeederState.IDLE, feeder);
    this.container = container;
  }

  @Override
  public void updateState() {
    switch (getState()) {
      case IDLE -> {
        if (container.getShooterManager().isShooting()) {
          setState(FeederState.FEEDING);
        }
      }
      case FEEDING -> {
        if (!container.getShooterManager().isShooting()) {
          setState(FeederState.IDLE);
        }
      }
      case REVERSE -> {}
    }
  }

  public Command startFeederShoot() {
    return setStateCommand(FeederState.FEEDING);
  }

  public Command revFeederShoot() {
    return setStateCommand(FeederState.REVERSE);
  }

  public Command stopFeederShoot() {
    return setStateCommand(FeederState.IDLE);
  }
}
