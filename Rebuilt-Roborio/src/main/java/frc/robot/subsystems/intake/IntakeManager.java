package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.util.MagicVirtualSubsystem;
import frc.robot.RobotContainer;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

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

    public IntakeManager(RobotContainer container) {
        intakeRoller = container.getIntakeRoller();
        intakePivot = container.getIntakePivot();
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
        return Commands.run(
                () -> {
                    switch (currentState) {
                        case STOWED, STOWED_SLOWLY:
                            break;
                        case PUSHING_UP, PUSHING_DOWN, AGITATING:
                            break;
                        case INTAKING:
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
                        case STOWED, STOWED_SLOWLY:
                            intakeRoller.intakeSTOPFunction();
                            break;
                        case PUSHING_UP, PUSHING_DOWN, AGITATING:
                            intakeRoller.intakeSTOPFunction();
                            break;
                        case INTAKING:
                            intakeRoller.intakeFWDFunction();
                            break;
                        case EJECTING:
                            intakeRoller.intakeREVFunction();
                            break;
                        case DOWNSTOPPED:
                            intakeRoller.intakeSTOPFunction();
                            break;
                        default:
                            Commands.none();
                    }
                },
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
                            if (pushUpStalledTime.calculate(
                                    intakePivot.getCurrentStator() > IntakeConstants.kIntakePivotStalledAmps)) {
                                pushDownSetpointRadians = Math.max(
                                        Math.min(
                                                intakePivot.getPosition() - IntakeConstants.kIntakeBackOffRadians,
                                                IntakeConstants.kIntakePushingAngleRad),
                                        IntakeConstants.kIntakeDeployedAngleRad);
                                setIntakeState(IntakeState.PUSHING_DOWN);
                            }
                            if (intakePivot.getPosition() > IntakeConstants.kIntakePushingAngleRad) {
                                timer.start();
                                if (timer.advanceIfElapsed(0.5)) {
                                    setIntakeState(IntakeState.AGITATING);
                                    timer.reset();
                                    timer.stop();
                                }
                            }
                            if (intakePivot.isAtSetpoint(IntakeConstants.kIntakeStowedAngleRad)) {
                                setIntakeState(IntakeState.AGITATING);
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
                            intakePivot.ejectingCommand();
                            break;
                        case DOWNSTOPPED:
                            intakePivot.manualDeployFunction();
                            break;
                        default:
                            Commands.none();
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
        return Commands.runOnce(() -> {
            if (currentState == IntakeState.STOWED || currentState == IntakeState.DOWNSTOPPED) {
                setIntakeState(IntakeState.INTAKING);
            } else {
                setIntakeState(IntakeState.DOWNSTOPPED);
            }
        });
    }

    public Command deployIntake() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.INTAKING);
        });
    }

    public Command stopRoller() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.DOWNSTOPPED);
        });
    }

    public Command stowIntake() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.STOWED);
        });
    }

    public Command stowIntakeSlowly() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.STOWED_SLOWLY);
        });
    }

    public Command ejectIntakeRoller() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.EJECTING);
        });
    }

    public Command pushIntakeUP() {
        return Commands.runOnce(() -> {
            setIntakeState(IntakeState.PUSHING_UP);
        });
    }

    public Command pushIntakeDOWN() {
        return Commands.runOnce(() -> {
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
