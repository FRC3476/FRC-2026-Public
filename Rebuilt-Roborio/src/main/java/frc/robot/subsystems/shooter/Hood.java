package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Hood extends ServoMotorSubsystem<MotorIO> {

    private final LoggedTunableNumber hoodVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 6);
    private final LoggedTunableNumber hoodPositionTunable = new LoggedTunableNumber(getName() + "/Position (Deg)", 77);
    private final Debouncer stallDebouncer = new Debouncer(HoodConstants.stalledDebounceSeconds);

    public Hood(ServoMotorSubsystemConfig config, MotorIO motorIO) {
        super(config, motorIO);
        // setMultiTurnPosition(Units.degreesToRadians(80));
        setDefaultCommand(Commands.runOnce(() -> this.setHoodAngle(HoodConstants.kHoodStowedAngleRadians), this));
    }

    public Command hoodVoltageSTOP() {
        return voltageCommand(() -> 0);
    }

    @Override
    public void periodic() {
        super.periodic();
        // if (isMotorStalled() && isAtSetpoint(HoodConstants.kReverseLimitRads)) {
        //     setHoodAngle(HoodConstants.kReverseLimitRads);
        // }
        Logger.recordOutput(getName() + "/isAtSetpoint", isAtSetpoint());
    }

    public boolean isMotorStalled() {
        return stallDebouncer.calculate(super.isMotorStalled(
                HoodConstants.stalledCurrentLimitAmps, HoodConstants.stalledVelocityLimitMetersPerSecond));
    }

    public boolean isAtSetpoint() {
        return Math.abs(getPositionSetpointUnits() - getPosition()) < HoodConstants.positionSetpointToleranceRadians;
    }

    public boolean isAtSetpoint(double setpoint) {
        return Math.abs(setpoint - getPosition()) < HoodConstants.positionSetpointToleranceRadians;
    }

    public void setHoodAngle(double angle) {
        setPositionSetpointImpl(angle);
    }

    public Command hoodPositionControl() {
        return positionSetpointCommand(() -> Units.degreesToRadians(hoodPositionTunable.getAsDouble()));
    }

    public Command hoodVoltageUP() {
        return voltageCommand(hoodVoltageTunable);
    }

    public Command hoodVoltageDOWN() {
        return voltageCommand(hoodVoltageTunable.negate());
    }

    public Command hoodVoltageUPIgnoringLimits() {
        return voltageIgnoringLimitsCommand(() -> 4.0);
    }

    public boolean isHoodDown() {
        return MathUtil.isNear(HoodConstants.kReverseLimitRads, getPosition(), Units.degreesToRadians(3));
    }

    public Command zeroHoodCommand() {
        return Commands.race(
                        Commands.waitSeconds(HoodConstants.zeroHoodDeadlineSeconds),
                        Commands.sequence(
                                hoodVoltageUPIgnoringLimits().until(() -> isMotorStalled()),
                                Commands.waitSeconds(0.1),
                                Commands.runOnce(() -> setCurrentPosition(HoodConstants.kReverseLimitRads), this)))
                .andThen(() -> setHoodAngle(HoodConstants.kHoodStowedAngleRadians))
                .withName("Zeroing Hood");
    }

    public Command setHoodZeroCommand() {
        return Commands.runOnce(() -> {
            setCurrentPosition(HoodConstants.kReverseLimitRads);
        });
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {hoodVoltageTunable, hoodPositionTunable};
    }
}
