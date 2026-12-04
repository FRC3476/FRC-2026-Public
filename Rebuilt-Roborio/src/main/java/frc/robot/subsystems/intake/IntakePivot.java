package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.canDevice.CanCoderIO;
import frc.lib.subsystems.canDevice.CanCoderInputsAutoLogged;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoder;
import frc.lib.subsystems.real.ServoMotorSubsystemWithCanCoderConfig;
import frc.lib.util.CTREUtil;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.Util;
import org.littletonrobotics.junction.Logger;

public class IntakePivot extends ServoMotorSubsystemWithCanCoder<MotorIO, CanCoderInputsAutoLogged, CanCoderIO> {
    private final LoggedTunableNumber intakePivotVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 6);

    private final LoggedTunableNumber intakePivotPositionTunable =
            new LoggedTunableNumber(getName() + "/Position (Deg)", 45.0);

    private final LoggedTunableNumber intakePivotVelocityTunable =
            new LoggedTunableNumber(getName() + "/Velocity (RadPS)", 45.0);

    public IntakePivot(ServoMotorSubsystemWithCanCoderConfig config, MotorIO io, CanCoderIO canCoderIO) {
        super(config, io, new CanCoderInputsAutoLogged(), canCoderIO);
        double expectedDiscontinuityPoint = CTREUtil.calculateCanCoderDiscontinuityPoint(
                IntakeConstants.kReverseLimitRad,
                IntakeConstants.kForwardLimitRad,
                (IntakeConstants.kForwardLimitRad + IntakeConstants.kReverseLimitRad) / 2.0,
                IntakeConstants.kSensorToPivotGearRatio,
                IntakeConstants.kUnitsToPivotRatio);
        if (!Util.epsilonEquals(
                expectedDiscontinuityPoint, IntakeConstants.kPivotMagnetDiscontinuityPointRotations, 0.01)) {
            System.out.println(
                    "WARNING: The calculated discontinuity point for the intake pivot is "
                            + expectedDiscontinuityPoint
                            + " rotations, but the actual discontinuity point is set to "
                            + IntakeConstants.kPivotMagnetDiscontinuityPointRotations
                            + " rotations. You may want to adjust the value of kPivotMagnetDiscontinuityPointRotations in IntakeConstants to be equal to the calculated value.");
        }
    }

    public void periodic() {
        super.periodic();
        Logger.recordOutput("Intake Pivot/isAtSetpoint", isAtSetpoint());
        Logger.recordOutput(
                "Intake Pivot/isAtSetpointForBoxCrunch", isAtSetpoint(IntakeConstants.kIntakeStowedAngleRad));
    }

    public boolean isAtSetpoint() {
        Logger.recordOutput("Intake/setpointDifference", Math.abs(getPositionSetpointUnits() - getPosition()));
        return MathUtil.isNear(getPositionSetpointUnits(), getPosition(), IntakeConstants.positionSetpointTolerance);
    }

    public boolean isAtSetpoint(double setpoint) {
        Logger.recordOutput("Intake/arbitrarySetpointDiff", Math.abs(setpoint - getPosition()));
        return MathUtil.isNear(setpoint, getPosition(), IntakeConstants.positionSetpointTolerance);
    }

    public boolean isPastPoint(double point) {
        Logger.recordOutput("Intake/pastPointDiff", Math.abs(point - getPosition()));
        return point < getPosition();
    }

    public Command pivotStopCommand() {
        return voltageCommand(() -> 0);
    }

    public void pivotStopFunction() {
        setVoltageImpl(0);
    }

    public Command pivotPositionControl() {
        return motionMagicSetpointCommandBlocking(
                () -> Units.degreesToRadians(intakePivotPositionTunable.getAsDouble()),
                IntakeConstants.kPivotToleranceRad);
    }

    public Command pivotVoltageUp() {
        return voltageCommand(intakePivotVoltageTunable);
    }

    public Command pivotVoltageDown() {
        return voltageCommand(intakePivotVoltageTunable.negate());
    }

    public Command manualStowCommand() {
        return motionMagicSetpointCommand(() -> IntakeConstants.kIntakeStowedAngleRad, 0);
    }

    public void manualStowFunction() {
        setMotionMagicSetpointImpl(IntakeConstants.kIntakeStowedAngleRad, 0);
    }

    public void manualStowSlowlyFunction() {
        setMotionMagicSetpointImpl(IntakeConstants.kIntakeStowedAngleRad, 1);
    }

    public void manualPushUpFunction() {
        setMotionMagicSetpointImpl(IntakeConstants.kIntakeStowedAngleRad, 0);
    }

    public Command manualDeployCommand() {
        return motionMagicSetpointCommand(() -> IntakeConstants.kIntakeDeployedAngleRad, 0);
    }

    public Command ejectingCommand() {
        return motionMagicSetpointCommand(() -> IntakeConstants.kIntakeEjectingAngleRad, 0);
    }

    public void manualDeployFunction() {
        setMotionMagicSetpointImpl(IntakeConstants.kIntakeDeployedAngleRad, 0);
    }

    public void setPositionFunction(double pos) {
        setMotionMagicSetpointImpl(pos, 0);
    }

    public Command pushingCommand() {
        return Commands.repeatingSequence(manualDeployCommand(), manualStowCommand());
    }

    public boolean isStalled() {
        return isMotorStalled(
                IntakeConstants.kIntakePivotStalledAmps, IntakeConstants.kIntakePivotStalledVelocityRadPS);
    }

    @Override
    public LoggedTunableNumber[] getTunables() {
        return new LoggedTunableNumber[] {intakePivotVoltageTunable, intakePivotPositionTunable};
    }
}
