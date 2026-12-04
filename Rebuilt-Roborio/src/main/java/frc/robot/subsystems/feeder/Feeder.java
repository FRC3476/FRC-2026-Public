package frc.robot.subsystems.feeder;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.real.FlywheelSubsystem;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;

public class Feeder extends FlywheelSubsystem<FlywheelIO> {
    private final LoggedTunableNumber feederVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 10);

    private final LoggedTunableNumber feederVelocityTunable =
            new LoggedTunableNumber(getName() + "/Velocity (RPM)", 2750);
    private final LoggedTunableNumber feederCurrentTunable = new LoggedTunableNumber(getName() + "/Current", 4);

    public Feeder(FlywheelSubsystemConfig leadConfig, FlywheelIO leadIO, FlywheelIO[] followerIo) {
        super(leadConfig, leadIO, followerIo);
    }

    @Override
    public void periodic() {
        super.periodic();
    }

    public void feederSTOP() {
        setVoltageImpl(0.0);
    }

    public void feederUP() {
        setTorqueCurrentFOCVelocityImpl(
                () -> Units.rotationsPerMinuteToRadiansPerSecond(feederVelocityTunable.getAsDouble()), 0);
    }

    public void feederDOWN() {
        setTorqueCurrentFOCVelocityImpl(
                () -> Units.rotationsPerMinuteToRadiansPerSecond(
                        feederVelocityTunable.negate().getAsDouble()),
                0);
    }

    @AutoLogOutput(key = "Feeder/velocitySetpoint")
    public double getVelocitySetpoint() {
        return getVelocitySetpointUnitsPerSecond();
    }

    @AutoLogOutput(key = "Feeder/isAtSetpoint")
    public boolean isAtSetpoint() {
        return Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity())
                < FeederConstants.velocitySetpointTolerance;
    }

    public Command feederSTOPCommand() {
        return voltageCommand(() -> 0);
    }

    public Command feederUPCommand() {
        return runEnd(() -> feederUP(), () -> feederSTOP());
    }

    public Command feederDOWNCommand() {
        return runEnd(() -> feederDOWN(), () -> feederSTOP());
    }

    public Command feederUPVoltageCommand() {
        return voltageCommand(feederCurrentTunable);
    }

    public Command feederDOWNVoltageCommand() {
        return voltageCommand(feederCurrentTunable.negate());
    }

    public Command feederCurrentUPCommand() {
        return setTorqueCurrentFOC(feederCurrentTunable);
    }

    public Command feederCurrentDOWNCommand() {
        return setTorqueCurrentFOC(feederCurrentTunable.negate());
    }

    public Command feederVelocityControlUP() {
        return setTorqueCurrentFOCVelocity(
                () -> Units.rotationsPerMinuteToRadiansPerSecond(feederVelocityTunable.getAsDouble()));
    }

    public Command feederVelocityControlDOWN() {
        return setTorqueCurrentFOCVelocity(() -> Units.rotationsPerMinuteToRadiansPerSecond(
                feederVelocityTunable.negate().getAsDouble()));
    }

    public Command feederVelocityControlSTOP() {
        return setTorqueCurrentFOCVelocity(() -> 0);
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {feederVoltageTunable, feederCurrentTunable, feederVelocityTunable};
    }
}
