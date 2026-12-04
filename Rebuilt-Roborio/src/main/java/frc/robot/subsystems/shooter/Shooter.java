package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.Slot1Configs;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.subsystems.FlywheelIO;
import frc.lib.subsystems.real.FlywheelSubsystem;
import frc.lib.subsystems.real.FlywheelSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.RobotState;
import frc.robot.subsystems.shooter.ShooterManager.ShooterOverride;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;

public class Shooter extends FlywheelSubsystem<FlywheelIO> {

    private boolean isShooting = false;
    // private Debouncer shooterDebouncer = new Debouncer(0.01);
    private boolean isPassing = false;

    private final LoggedTunableNumber shooterVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 6.0);
    private final LoggedTunableNumber shooterVoltageVelocityTunable =
            new LoggedTunableNumber(getName() + "/VelocityVolt (RPM)", 0.0);
    private final LoggedTunableNumber shooterCurrentTunable = new LoggedTunableNumber(getName() + "/Current", 0.0);
    private final LoggedTunableNumber shooterCurrentVelocityTunable =
            new LoggedTunableNumber(getName() + "/VelocityTCFOC (RPM)", 0.0);

    private final LoggedTunableNumber shooterSpinUpRPM = new LoggedTunableNumber(
            getName() + "/VelocitySpinUPFOC (RPM)", Units.rotationsPerMinuteToRadiansPerSecond(1500));

    private final LoggedTunableNumber recoveryKP =
            new LoggedTunableNumber(getName() + "/Recovery/kP", ShooterConstants.Tunable_Shooter_Recovery_kP);
    private final LoggedTunableNumber recoveryKI =
            new LoggedTunableNumber(getName() + "/Recovery/kI", ShooterConstants.Tunable_Shooter_Recovery_kI);
    private final LoggedTunableNumber recoveryKD =
            new LoggedTunableNumber(getName() + "/Recovery/kD", ShooterConstants.Tunable_Shooter_Recovery_kD);
    private final LoggedTunableNumber recoveryEnterErrorRPM = new LoggedTunableNumber(
            getName() + "/Recovery/EnterErrorRPM",
            Units.radiansPerSecondToRotationsPerMinute(ShooterConstants.RECOVERY_SLOT_ENTER_ERROR_RAD_PS));
    private final LoggedTunableNumber recoveryExitErrorRPM = new LoggedTunableNumber(
            getName() + "/Recovery/ExitErrorRPM",
            Units.radiansPerSecondToRotationsPerMinute(ShooterConstants.RECOVERY_SLOT_EXIT_ERROR_RAD_PS));

    private boolean inRecoverySlot = false;

    private boolean isPreSpinUp = ShooterConstants.isShooterPreSpinUp;

    public Shooter(FlywheelSubsystemConfig leadConfig, FlywheelIO leadIo, FlywheelIO[] followerIo) {

        super(leadConfig, leadIo, followerIo);
        System.out.println("========" + leadConfig.followers[0].name + "===============");

        setDefaultCommand(Commands.run(
                () -> {
                    if (RobotState.spinUpDisabled) {
                        super.setVoltageImpl(0);
                    } else {
                        super.setTorqueCurrentFOCVelocityImpl(() -> (ShooterConstants.PRE_SHIFT_SPINUP_RadPS), 0);
                    }
                },
                this));
    }

    @Override
    public void periodic() {
        super.periodic();
        LoggedTunableNumber.ifChanged(
                hashCode(),
                () -> io.setSlot1Configs(new Slot1Configs()
                        .withKP(recoveryKP.getAsDouble())
                        .withKI(recoveryKI.getAsDouble())
                        .withKD(recoveryKD.getAsDouble())
                        .withKS(ShooterConstants.Tunable_Shooter_kS)
                        .withKV(ShooterConstants.Tunable_Shooter_kV)),
                recoveryKP,
                recoveryKI,
                recoveryKD);
    }

    public void setIsPassing(boolean isPassing) {
        this.isPassing = isPassing;
    }

    public boolean getIsPassing() {
        return this.isPassing;
    }

    @AutoLogOutput(key = "Shooter/activeSlot")
    public int getActiveSlot() {
        return inRecoverySlot ? ShooterConstants.RECOVERY_SLOT_INDEX : 0;
    }

    public void setShooterCurrentFOCVelocity(DoubleSupplier velocity) {
        double setpoint = velocity.getAsDouble();
        int slot = 0;
        setTorqueCurrentFOCVelocityImpl(() -> setpoint, slot);
    }

    public void setShooterCurrentFOCVelocity(DoubleSupplier velocity, ShooterOverride override) {
        // double setpoint = velocity.getAsDouble();
        // double error = Math.abs(setpoint - getVelocity());
        // double enter = Units.rotationsPerMinuteToRadiansPerSecond(recoveryEnterErrorRPM.getAsDouble());
        // double exit = Units.rotationsPerMinuteToRadiansPerSecond(recoveryExitErrorRPM.getAsDouble());
        // if (inRecoverySlot) {
        //     if (error < exit) inRecoverySlot = false;
        // } else {
        //     if (error > enter) inRecoverySlot = true;
        // }
        int slot = getActiveSlot();
        setTorqueCurrentFOCVelocityImpl(velocity, slot);
    }

    @AutoLogOutput(key = "Shooter/velocitySetpoint")
    public double getVelocitySetpoint() {
        return getVelocitySetpointUnitsPerSecond();
    }

    @AutoLogOutput(key = "Shooter/velocitySetpointRPM")
    public double getVelocitySetpointRPM() {
        return Units.radiansPerSecondToRotationsPerMinute(getVelocitySetpointUnitsPerSecond());
    }

    @AutoLogOutput(key = "Shooter/isAtSetpoint")
    public boolean isAtSetpoint() {
        return Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity())
                < (isPassing
                        ? (ShooterConstants.passingVelocitySetpointTolerance)
                        : ShooterConstants.velocitySetpointTolerance);
    }

    private void setPreSpinUp(boolean isOn) {
        isPreSpinUp = isOn;
    }

    public boolean getPreSpinUp() {
        return this.isPreSpinUp;
    }

    public Command togglePreSpinUp() {
        return Commands.runOnce(() -> setPreSpinUp(!isPreSpinUp));
    }

    public Command defaultCommand() {
        return voltageCommand(() -> 0).alongWith(Commands.run(() -> isShooting = false));
    }

    public Command shooterSTOP() {
        return voltageCommand(() -> 0);
    }

    public Command shooterON() {
        return velocitySetpointCommand(
                () -> Units.rotationsPerMinuteToRadiansPerSecond(shooterVoltageVelocityTunable.getAsDouble()));
    }

    public Command shooterREV() {
        return velocitySetpointCommand(
                () -> -Units.rotationsPerMinuteToRadiansPerSecond(shooterVoltageVelocityTunable.getAsDouble()));
    }

    public Command shooterVoltageON() {
        return voltageCommand(shooterVoltageTunable);
    }

    public Command shooterTorqueON() {
        return setTorqueCurrentFOC(shooterCurrentTunable);
    }

    public Command shooterTorqueFoCVelocityON() {
        return setTorqueCurrentFOCVelocity(
                () -> Units.rotationsPerMinuteToRadiansPerSecond(shooterCurrentVelocityTunable.getAsDouble()));
    }

    public Command shooterTorqueFoCActiveShiftON() {
        return setTorqueCurrentFOCVelocity(() -> shooterSpinUpRPM.getAsDouble());
    }

    public Command shooterVoltageREV() {
        return voltageCommand(shooterVoltageTunable.negate());
    }

    public void setShooting(boolean shooting) {
        isShooting = shooting;
    }

    public boolean getIsShooting() {
        return isShooting;
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {
            shooterVoltageTunable,
            shooterVoltageVelocityTunable,
            shooterCurrentTunable,
            shooterCurrentVelocityTunable,
            recoveryKP,
            recoveryKI,
            recoveryKD,
            recoveryEnterErrorRPM,
            recoveryExitErrorRPM
        };
    }
}
