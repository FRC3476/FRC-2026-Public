package frc.robot.subsystems.box;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Box extends ServoMotorSubsystem<MotorIO> {

    private final LoggedTunableNumber boxVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 8);
    private final Debouncer stallDebouncer = new Debouncer(BoxConstants.stalledDebounceSeconds);
    private final Debouncer stowStallDebouncer = new Debouncer(BoxConstants.stalledDebounceSeconds);

    public enum BoxState {
        STOWED,
        PUSHING_STOW,
        // BACKING_OFF,
        EXTEND,
        CLIMB,
        NONE
    }

    private BoxState state = BoxState.STOWED;
    private BoxState override = BoxState.NONE;
    private double backOffSetpointMeters = 0.0;

    public Box(ServoMotorSubsystemConfig config, MotorIO motorIO) {
        super(config, motorIO);
        this.setDefaultCommand(boxDefault());
    }

    @Override
    public void periodic() {
        super.periodic();
        Logger.recordOutput("Box/BoxState", state);
    }

    public void setBoxState(BoxState state) {
        this.state = state;
    }

    public Command boxDefault() {
        return Commands.run(
                () -> {
                    if (override != BoxState.NONE) {
                        setBoxState(override);
                    }
                    switch (state) {
                        case PUSHING_STOW:
                            // if (stowStallDebouncer.calculate(isStalled())) {
                            //     backOffSetpointMeters = Math.min(
                            //             getPosition() + BoxConstants.BOX_STOW_BACKOFF_METERS,
                            //             BoxConstants.BOX_EXTENSTION_POSITION_METERS);
                            //     setBoxState(BoxState.BACKING_OFF);
                            // } else

                            if (MathUtil.isNear(
                                    BoxConstants.BOX_STOW_POSITION_METERS,
                                    getPosition(),
                                    BoxConstants.BOX_POSITION_TOLERANCE_METERS)) {
                                setBoxState(BoxState.STOWED);
                            }
                            break;
                        // case BACKING_OFF:
                        //     if (MathUtil.isNear(
                        //             backOffSetpointMeters, getPosition(),
                        // BoxConstants.BOX_POSITION_TOLERANCE_METERS)) {
                        //         setBoxState(BoxState.PUSHING_STOW);
                        //     }
                        //     break;
                        case STOWED:
                            break;
                        case EXTEND:
                            if (isStalled()
                                    && !MathUtil.isNear(
                                            BoxConstants.BOX_EXTENSTION_POSITION_METERS,
                                            getPosition(),
                                            BoxConstants.BOX_POSITION_TOLERANCE_METERS)) {
                                setBoxState(BoxState.STOWED);
                            }
                            break;
                        case CLIMB:
                            break;
                        default:
                            break;
                    }

                    switch (state) {
                        case STOWED:
                        case PUSHING_STOW:
                            boxStowFunction();
                            break;
                        // case BACKING_OFF:
                        //     setPositionSetpointImpl(backOffSetpointMeters);
                        //     break;
                        case EXTEND:
                            boxExtendFunction();
                            break;
                        case CLIMB:
                            if (getPosition() > BoxConstants.BOX_CLIMBED_POSITION_METERS + Units.inchesToMeters(0.4)) {
                                boxClimbFunction();
                            } else {
                                setPositionSetpointImpl(BoxConstants.BOX_CLIMBED_POSITION_METERS);
                            }

                            break;
                        default:
                            Commands.none();
                    }
                },
                this);
    }

    public void setBoxOverride(BoxState override) {
        this.override = override;
    }

    @AutoLogOutput(key = "Box/Override State")
    public BoxState getBoxOverride() {
        return override;
    }

    @AutoLogOutput(key = "Box/State")
    public BoxState getBoxState() {
        return state;
    }

    public Command setPushingStow() {
        return Commands.runOnce(() -> setBoxState(BoxState.PUSHING_STOW));
    }

    public Command setExtend() {
        return Commands.runOnce(() -> setBoxState(BoxState.EXTEND));
    }

    public Command setClimb() {
        return Commands.runOnce(() -> setBoxState(BoxState.CLIMB));
    }

    public Command boxUPCommand() {
        return voltageCommand(() -> boxVoltageTunable.getAsDouble());
    }

    public Command boxDOWNCommand() {
        return voltageCommand(() -> -boxVoltageTunable.getAsDouble());
    }

    public Command boxDOWNIgnoringLimitsCommand() {
        return voltageIgnoringLimitsCommand(() -> -8.0);
    }

    public Command boxSTOPCommand() {
        return voltageCommand(() -> 0);
    }

    public Command boxEXTENDCommand() {
        return motionMagicSetpointCommand(() -> BoxConstants.BOX_EXTENSTION_POSITION_METERS);
    }

    public Command boxSTOWCommand() {
        return motionMagicSetpointCommand(() -> BoxConstants.BOX_STOW_POSITION_METERS);
    }

    public Command boxCLIMBCommand() {
        return motionMagicSetpointCommand(() -> BoxConstants.BOX_CLIMBED_POSITION_METERS);
    }

    public Command zeroBoxCommand() {
        return Commands.race(
                        Commands.waitSeconds(BoxConstants.zeroBoxDeadlineSeconds),
                        Commands.sequence(
                                boxDOWNIgnoringLimitsCommand().until(() -> isStalled()),
                                Commands.runOnce(() -> setCurrentPosition(BoxConstants.zeroBoxPosition))))
                .withName("Zeroing BOX")
                .andThen(setPushingStow());
    }

    public Command setBoxZeroCommand() {
        return Commands.runOnce(() -> {
            setCurrentPositionAsZero();
        });
    }
    ;

    public void boxUPFunction() {
        setVoltageImpl(boxVoltageTunable.getAsDouble());
    }

    public void boxDOWNFunction() {
        setVoltageImpl(-boxVoltageTunable.getAsDouble());
    }

    public void boxSTOPFunction() {
        setVoltageImpl(0);
    }

    public void boxExtendFunction() {
        setPositionSetpointImpl(BoxConstants.BOX_EXTENSTION_POSITION_METERS);
    }

    public void boxStowFunction() {
        setPositionSetpointImpl(BoxConstants.BOX_STOW_POSITION_METERS);
    }

    public void boxClimbFunction() {
        setVoltageImpl(-12.0);
    }

    @AutoLogOutput(key = "Box/isAtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(getPositionSetpointUnits(), getPosition(), BoxConstants.BOX_POSITION_TOLERANCE_METERS);
    }

    public boolean isAtSetpoint(double setpoint) {
        return MathUtil.isNear(setpoint, getPosition(), BoxConstants.BOX_POSITION_TOLERANCE_METERS);
    }

    public boolean isBoxExtended() {
        return MathUtil.isNear(BoxConstants.BOX_EXTENSTION_POSITION_METERS, getPosition(), Units.inchesToMeters(1));
    }

    public boolean isBoxStowed() {
        return MathUtil.isNear(BoxConstants.BOX_STOW_POSITION_METERS, getPosition(), Units.inchesToMeters(1));
    }

    @AutoLogOutput(key = "Box/isTopHalf")
    public boolean isBoxTopHalf() {
        return getPosition() > (BoxConstants.BOX_EXTENSTION_POSITION_METERS / 2.0);
    }

    @AutoLogOutput(key = "Box/isBottomHalf")
    public boolean isBoxBottomHalf() {
        return getPosition() < (BoxConstants.BOX_EXTENSTION_POSITION_METERS / 2.0);
    }

    public boolean isClimbed() {
        return state == BoxState.CLIMB;
    }

    @AutoLogOutput(key = "Box/isStalled")
    public boolean isStalled() {
        return stallDebouncer.calculate(
                isMotorStalled(BoxConstants.kBoxElevatorStalledAmps, BoxConstants.kBoxVelocityRadPS));
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {boxVoltageTunable};
    }
}
