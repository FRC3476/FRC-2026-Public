package first.robot.subsystems.intake;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;

import first.lib.subsystems.StateMachine;
import first.robot.RobotContainer;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

public class IntakeManager extends StateMachine<IntakeState> {

  private final IntakePivot intakePivot;
  private double pushDownSetpointRadians = 0;
  private Timer timer = new Timer();
  private Debouncer pushUpStalledTime;

  public IntakeManager(RobotContainer container) {
    this(container.getIntakePivot(), container.getIntakeRoller());
  }

  private IntakeManager(IntakePivot intakePivot, IntakeRoller intakeRoller) {
    super("IntakeManager", IntakeState.IDLE, intakePivot, intakeRoller);
    this.intakePivot = intakePivot;
    timer.stop();
    pushUpStalledTime = new Debouncer(0.2);
  }

  @Override
  public void updateState() {
    switch (getState()) {
      case STOWED, IDLE, INTAKING, EJECTING, DOWNSTOPPED -> {}
      case PUSHING_UP -> {
        if (pushUpStalledTime.calculate(intakePivot.isStalled())) {
          // Require a fresh stall on the next push so one jam does not walk the arm down.
          pushUpStalledTime.calculate(false);
          setPushDownSetpointRadians(
              Math.max(Math.min(intakePivot.getPosition() - IntakeConstants.BACK_OFF_RADIANS,
                  IntakeConstants.PUSHING_ANGLE_RAD), IntakeConstants.DEPLOYED_ANGLE_RAD));
          timer.reset();
          timer.stop();
          setState(IntakeState.PUSHING_DOWN);
        } else if (intakePivot.isAtSetpoint(IntakeConstants.STOWED_ANGLE_RAD)) {
          setState(IntakeState.AGITATING);
        } else if (intakePivot.getPosition() > IntakeConstants.PUSHING_ANGLE_RAD) {
          timer.start();
          if (timer.advanceIfElapsed(0.5)) {
            setState(IntakeState.AGITATING);
            timer.reset();
            timer.stop();
          }
        } else {
          timer.reset();
          timer.stop();
        }
      }
      case AGITATING -> {
        if (intakePivot.isAtSetpoint(IntakeConstants.PUSHING_ANGLE_RAD)) {
          timer.start();
          if (timer.advanceIfElapsed(0.25)) {
            setState(IntakeState.PUSHING_UP);
          }
        } else {
          timer.reset();
          timer.stop();
        }
      }
      case PUSHING_DOWN -> {
        if (intakePivot.isAtSetpoint()) {
          setState(IntakeState.PUSHING_UP);
        }
      }
    }
  }

  private void setPushDownSetpointRadians(double radians) {
    pushDownSetpointRadians = radians;
  }

  public double getPushDownSetpointRadians() {
    return pushDownSetpointRadians;
  }

  public Command toggleIntake() {
    return Commands.either(setStateCommand(IntakeState.DOWNSTOPPED), setStateCommand(IntakeState.INTAKING),
        () -> getState() == IntakeState.INTAKING);
  }

  public Command intake() {
    return setStateCommand(IntakeState.INTAKING);
  }

  public Command downstop() {
    return setStateCommand(IntakeState.DOWNSTOPPED);
  }

  public Command stow() {
    return setStateCommand(IntakeState.STOWED);
  }

  public Command eject() {
    return setStateCommand(IntakeState.EJECTING);
  }

  public Command pushUp() {
    return setStateCommand(IntakeState.PUSHING_UP);
  }

  public Command pushDown() {
    return setStateCommand(IntakeState.PUSHING_DOWN);
  }

  public boolean isIntaking() {
    return getState() == IntakeState.INTAKING;
  }
}
