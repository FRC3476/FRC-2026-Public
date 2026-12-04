package frc.robot.subsystems.intake;

import frc.lib.util.MagicVirtualSubsystem;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

public class IntakeManager extends MagicVirtualSubsystem {

  public enum IntakeState {
    STOWED,
    STOWED_SLOWLY,
    INTAKING,
    EJECTING,
    PUSHING_DOWN,
    AGITATING,
    PUSHING_UP,
    DOWNSTOPPED
  }

  private IntakePivot intakePivot;
  private IntakeRoller intakeRoller;
  private IntakeState currentState;
  private double pushDownSetpointRadians = 0;
  private Timer timer = new Timer();
  private Debouncer pushUpStalledTime;

  public IntakeManager(IntakePivot intakePivot, IntakeRoller intakeRoller) {
    this.intakeRoller = intakeRoller;
    this.intakePivot = intakePivot;
    currentState = IntakeState.STOWED;
    timer.stop();
    pushUpStalledTime = new Debouncer(0.2);

    // Mark manager as disabled if both subsystems are disabled
    if (intakeRoller.isDisabled() && intakePivot.isDisabled()) {
      setDisabled(true);
    }
    intakePivot.setDefaultCommand(pivotDefault());
    intakeRoller.setDefaultCommand(rollerDefault());
  }

  @Override
  public void periodic() {
    Logger.recordOutput("IntakeManager/State", currentState);
  }

  public Command rollerDefault() {
    return Commands.runEnd(
        () -> {
          switch (currentState) {
            case INTAKING -> intakeRoller.intakeFWDFunction();
            case EJECTING -> intakeRoller.intakeREVFunction();
            default -> intakeRoller.intakeSTOPFunction();
          }
        },
        intakeRoller::stop,
        intakeRoller);
  }

  public Command pivotDefault() {
    return Commands.run(
        () -> {
          switch (currentState) {
            case STOWED:
              break;
            case STOWED_SLOWLY:
              if (MathUtil.isNear(
                  intakePivot.getPositionSetpointUnits(),
                  intakePivot.getPosition(),
                  IntakeConstants.positionSetpointTolerance)) {
                setIntakeState(IntakeState.STOWED);
              }
              break;
            case INTAKING:
              break;
            case PUSHING_UP:
              if (pushUpStalledTime.calculate(intakePivot.isStalled())) {
                // Require a fresh stall on the next push so one jam does not walk the arm down.
                pushUpStalledTime.calculate(false);
                pushDownSetpointRadians =
                    Math.max(
                        Math.min(
                            intakePivot.getPosition() - IntakeConstants.kIntakeBackOffRadians,
                            IntakeConstants.kIntakePushingAngleRad),
                        IntakeConstants.kIntakeDeployedAngleRad);
                timer.reset();
                timer.stop();
                setIntakeState(IntakeState.PUSHING_DOWN);
              } else if (intakePivot.isAtSetpoint(IntakeConstants.kIntakeStowedAngleRad)) {
                setIntakeState(IntakeState.AGITATING);
              } else if (intakePivot.getPosition() > IntakeConstants.kIntakePushingAngleRad) {
                timer.start();
                if (timer.advanceIfElapsed(0.5)) {
                  setIntakeState(IntakeState.AGITATING);
                  timer.reset();
                  timer.stop();
                }
              } else {
                timer.reset();
                timer.stop();
              }
              break;
            case AGITATING:
              if (intakePivot.isAtSetpoint(IntakeConstants.kIntakePushingAngleRad)) {
                timer.start();
                if (timer.advanceIfElapsed(0.25)) {
                  setIntakeState(IntakeState.PUSHING_UP);
                }
              } else {
                timer.reset();
                timer.stop();
              }

              break;

            case PUSHING_DOWN:
              if (
              // pushDownTime.calculate(
              intakePivot.isAtSetpoint()
              // )
              ) {
                setIntakeState(IntakeState.PUSHING_UP);
              }
              break;
            case EJECTING:
              break;
            case DOWNSTOPPED:
              break;
            default:
              break;
          }
          // set motor commands
          switch (currentState) {
            case STOWED:
              intakePivot.manualStowFunction();
              break;
            case STOWED_SLOWLY:
              intakePivot.manualStowSlowlyFunction();
              break;
            case INTAKING:
              intakePivot.manualDeployFunction();
              break;
            case PUSHING_UP:
              intakePivot.manualPushUpFunction();
              break;
            case PUSHING_DOWN:
              intakePivot.setPositionFunction(pushDownSetpointRadians);
              break;
            case AGITATING:
              intakePivot.setPositionFunction(IntakeConstants.kIntakePushingAngleRad);
              break;
            case EJECTING:
              intakePivot.ejectingFunction();
              break;
            case DOWNSTOPPED:
              intakePivot.manualDeployFunction();
              break;
            default:
              break;
          }
        },
        intakePivot);
  }

  @Override
  public void simulationPeriodic() {}

  public void setIntakeState(IntakeState state) {
    currentState = state;
  }

  public Command toggleIntake() {
    return Commands.runOnce(
        () -> {
          if (currentState == IntakeState.STOWED || currentState == IntakeState.DOWNSTOPPED) {
            setIntakeState(IntakeState.INTAKING);
          } else {
            setIntakeState(IntakeState.DOWNSTOPPED);
          }
        });
  }

  public Command deployIntake() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.INTAKING);
        });
  }

  public Command stopRoller() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.DOWNSTOPPED);
        });
  }

  public Command stowIntake() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.STOWED);
        });
  }

  public Command stowIntakeSlowly() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.STOWED_SLOWLY);
        });
  }

  public Command ejectIntakeRoller() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.EJECTING);
        });
  }

  public Command pushIntakeUP() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.PUSHING_UP);
        });
  }

  public Command pushIntakeDOWN() {
    return Commands.runOnce(
        () -> {
          setIntakeState(IntakeState.PUSHING_DOWN);
        });
  }

  public boolean isIntaking() {
    return currentState == IntakeState.INTAKING;
  }

  @AutoLogOutput
  public IntakeState getIntakeState() {
    return currentState;
  }
}
