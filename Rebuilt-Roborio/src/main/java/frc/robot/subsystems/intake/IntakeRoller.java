package frc.robot.subsystems.intake;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowers;
import frc.lib.subsystems.real.ServoMotorSubsystemWithFollowersConfig;
import frc.lib.util.LoggedTunableNumber;

public class IntakeRoller extends ServoMotorSubsystemWithFollowers<MotorIO> {
    private final LoggedTunableNumber intakeRollerVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 8);
    private final LoggedTunableNumber autoIntakeRollerVoltageTunable =
            new LoggedTunableNumber(getName() + "/Voltage", 12);
    private final LoggedTunableNumber intakeRollerVelocityTunable =
            new LoggedTunableNumber(getName() + "/Velocity", Units.rotationsPerMinuteToRadiansPerSecond(4000));

    public IntakeRoller(ServoMotorSubsystemWithFollowersConfig config, MotorIO lead, MotorIO[] followers) {
        super(config, lead, followers);
    }

    public Command intakeSTOPCommand() {
        return voltageCommand(() -> 0.0);
    }

    public void intakeSTOPFunction() {
        setVoltageImpl(0.0);
    }

    public Command intakeFWDCommand() {
        return voltageCommand(intakeRollerVoltageTunable);
    }

    public void intakeFWDFunction() {
        if (edu.wpi.first.wpilibj.RobotState.isAutonomous()) {
            setVoltageImpl(autoIntakeRollerVoltageTunable.getAsDouble());
        } else {
            setVoltageImpl(intakeRollerVoltageTunable.getAsDouble());
        }
    }

    public Command intakeFWDVelocityCommand() {
        return velocitySetpointCommand(intakeRollerVelocityTunable, 0);
    }

    public void intakeFWDVelocityFunction() {
        setVelocitySetpointImpl(intakeRollerVelocityTunable.getAsDouble(), 0);
    }

    public Command intakeREVCommand() {
        return voltageCommand(intakeRollerVoltageTunable.negate());
    }

    public void intakeREVFunction() {
        setVoltageImpl(intakeRollerVoltageTunable.negate().getAsDouble());
    }

    public Command intakeREVVelocityCommand() {
        return velocitySetpointCommand(intakeRollerVelocityTunable.negate(), 0);
    }

    public void intakeREVVelocityFunction() {
        setVelocitySetpointImpl(intakeRollerVelocityTunable.negate().getAsDouble(), 0);
    }

    public boolean isStalled() {
        return isMotorStalled(IntakeConstants.kIntakeRollerStalledAmps, IntakeConstants.kIntakeRollerVelocityRadPS);
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {intakeRollerVoltageTunable};
    }
}
