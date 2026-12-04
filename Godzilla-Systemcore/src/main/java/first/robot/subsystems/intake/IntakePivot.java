package first.robot.subsystems.intake;

import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.framework.RobotBase;

import first.lib.subsystems.GenericSubsystemWithCanCoder;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.inputs.CanCoderInputsAutoLogged;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

public class IntakePivot extends GenericSubsystemWithCanCoder<MotorIO, CanCoderInputsAutoLogged> {

  // Tunable numbers for manual testing
  private static final LoggedTunableNumber pivotManualTestVolts = new LoggedTunableNumber("Intake/PivotManualTestVolts",
      1.0);

  public IntakePivot(RobotContainer container, GenericSubsystemWithCanCoderConfig config, boolean disabled) {
    super(config, disabled, new CanCoderInputsAutoLogged());
    if (!disabled && RobotBase.isReal()) {
      // The CANcoder turns PIVOT_STM times per pivot turn: pick the turn nearest the stowed (up) position.
      seedPositionFromAbsolute(IntakeConstants.PIVOT_UP_HARD_STOP_POSITION);
    }
    Command hold = Commands.idle(this);
    Command down = holdPosition(IntakeConstants.PIVOT_INTAKE_POSITION);
    setDefaultCommand(new StateCommand<>(IntakeState.class,
        Map.ofEntries(
            Map.entry(IntakeState.NONE, hold),
            Map.entry(IntakeState.STOW, holdPosition(IntakeConstants.PIVOT_UP_POSITION)),
            Map.entry(IntakeState.INTAKE, down),
            Map.entry(IntakeState.REJECT_CORAL, down),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL, hold),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_STAGED, hold),
            Map.entry(IntakeState.REJECT_INTAKE_CORAL_HANDOFF, hold),
            Map.entry(IntakeState.HAND_OFF, hold),
            Map.entry(IntakeState.IDLE, down),
            Map.entry(IntakeState.SCORING, down),
            Map.entry(IntakeState.SCORING_PREP, down),
            Map.entry(IntakeState.JAM_DETECTED, down)),
        () -> container.getIntakeManager().getState()).withName("Intake Pivot StateCommand"));
  }

  /** Motion magic to a position every loop; leaves the request in place when it ends. */
  private Command holdPosition(double radians) {
    return run(() -> setMotionMagicSetpointImpl(radians, 0));
  }

  public boolean isPivotAtSetpoint(double setpoint) {
    return Math.abs(getPosition() - setpoint) < IntakeConstants.PIVOT_TOLERANCE_RADIANS;
  }

  public double getCurrentPivotPosition() {
    return getPosition();
  }

  public Command setPivotDownCommand() {
    return motionMagicSetpointCommand(() -> IntakeConstants.PIVOT_INTAKE_POSITION);
  }

  public Command setPivotUpCommand() {
    return motionMagicSetpointCommand(() -> IntakeConstants.PIVOT_UP_POSITION);
  }

  public Command setPivotScoringCommand() {
    return motionMagicSetpointCommand(() -> IntakeConstants.PIVOT_SCORING_POSITION);
  }

  /**
   * Set the CANcoder offset so the pivot's current pose, resting on its up hard stop, reads
   * PIVOT_UP_HARD_STOP_POSITION.
   */
  public Command zeroPivotAtPivotUp() {
    // Zero with the intake resting on its up hard stop.
    return Commands.runOnce(() -> zeroMagnetOffsetImpl(IntakeConstants.PIVOT_UP_HARD_STOP_POSITION), this);
  }

  // Manual test functions for intake pivot
  public Command pivotManualTestForward() {
    return voltageCommand(pivotManualTestVolts);
  }

  public Command pivotManualTestReverse() {
    return voltageCommand(() -> -pivotManualTestVolts.get());
  }

  /** One-shot 0 V, so the subsystem's state-machine default command takes over again. */
  public Command pivotStop() {
    return Commands.runOnce(() -> setVoltageImpl(0.0), this).withName(getName() + " Stop");
  }
}
