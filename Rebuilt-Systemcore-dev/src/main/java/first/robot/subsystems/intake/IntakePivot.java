package first.robot.subsystems.intake;

import first.lib.subsystems.inputs.CanCoderInputsAutoLogged;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Stream;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;

import first.lib.subsystems.GenericSubsystemWithCanCoder;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.CTREUtil;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.Util;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

public class IntakePivot extends GenericSubsystemWithCanCoder<MotorIO, CanCoderInputsAutoLogged> {
  private final LoggedTunableNumber intakePivotVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 6);

  private final LoggedTunableNumber intakePivotPositionTunable = new LoggedTunableNumber(getName() + "/Position (Deg)",
      45.0);

  public IntakePivot(RobotContainer container, GenericSubsystemWithCanCoderConfig config, boolean disabled) {
    super(config, disabled, new CanCoderInputsAutoLogged());
    double expectedDiscontinuityPoint = CTREUtil.calculateCanCoderDiscontinuityPoint(IntakeConstants.REVERSE_LIMIT_RAD,
        IntakeConstants.FORWARD_LIMIT_RAD, (IntakeConstants.FORWARD_LIMIT_RAD + IntakeConstants.REVERSE_LIMIT_RAD)
            / 2.0,
        IntakeConstants.SENSOR_TO_PIVOT_GEAR_RATIO, IntakeConstants.UNITS_TO_PIVOT_RATIO);
    if (!Util.epsilonEquals(expectedDiscontinuityPoint, IntakeConstants.PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS,
        0.01)) {
      System.out.println("WARNING: The calculated discontinuity point for the intake pivot is "
          + expectedDiscontinuityPoint + " rotations, but the actual discontinuity point is set to "
          + IntakeConstants.PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS
          + " rotations. You may want to adjust the value of PIVOT_MAGNET_DISCONTINUITY_POINT_ROTATIONS in IntakeConstants to be equal to the calculated value.");
    }
    setDefaultCommand(new StateCommand<>(IntakeState.class,
        Map.of(
            IntakeState.IDLE, stop(),
            IntakeState.STOWED, stow(),
            IntakeState.INTAKING, deploy(),
            IntakeState.PUSHING_UP, motionMagicSetpointCommand(() -> IntakeConstants.STOWED_ANGLE_RAD, 0),
            IntakeState.PUSHING_DOWN, positionSetpointCommand(() -> container.getIntakeManager()
                .getPushDownSetpointRadians()),
            IntakeState.AGITATING, positionSetpointCommand(() -> IntakeConstants.PUSHING_ANGLE_RAD),
            IntakeState.EJECTING, eject(),
            IntakeState.DOWNSTOPPED, deploy()),
        () -> container.getIntakeManager().getState()));
  }

  public void periodic() {
    super.periodic();
    Logger.recordOutput("Intake Pivot/isAtSetpointForBoxCrunch", isAtSetpoint(IntakeConstants.STOWED_ANGLE_RAD));
  }

  @AutoLogOutput(key = "Intake Pivot/isAtSetpoint")
  public boolean isAtSetpoint() {
    return MathUtil.isNear(getPositionSetpointUnits(), getPosition(), IntakeConstants.POSITION_TOLERANCE_RAD);
  }

  public boolean isAtSetpoint(double setpoint) {
    return MathUtil.isNear(setpoint, getPosition(), IntakeConstants.POSITION_TOLERANCE_RAD);
  }

  public Command stop() {
    return voltageCommand(() -> 0);
  }

  public Command manualPosition() {
    return motionMagicSetpointCommandBlocking(() -> Units.degreesToRadians(intakePivotPositionTunable.getAsDouble()),
        IntakeConstants.POSITION_TOLERANCE_RAD);
  }

  public Command upVoltage() {
    return voltageCommand(intakePivotVoltageTunable);
  }

  public Command downVoltage() {
    return voltageCommand(intakePivotVoltageTunable.negate());
  }

  public Command stow() {
    return motionMagicSetpointCommand(() -> IntakeConstants.STOWED_ANGLE_RAD, 0);
  }

  public Command deploy() {
    return motionMagicSetpointCommand(() -> IntakeConstants.DEPLOYED_ANGLE_RAD, 0);
  }

  public Command eject() {
    return motionMagicSetpointCommand(() -> IntakeConstants.EJECTING_ANGLE_RAD, 0);
  }

  public Command push() {
    return Commands.repeatingSequence(deploy(), stow());
  }

  public boolean isStalled() {
    return isMotorStalled(IntakeConstants.INTAKE_PIVOT_STALLED_AMPS,
        IntakeConstants.INTAKE_PIVOT_STALLED_VELOCITY_RAD_PS);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()),
            Arrays.stream(new LoggedTunableNumber[] {intakePivotVoltageTunable, intakePivotPositionTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
