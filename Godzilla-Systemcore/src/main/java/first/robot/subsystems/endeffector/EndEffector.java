package first.robot.subsystems.endeffector;

import first.lib.subsystems.GenericSubsystemWithCanCoder;
import first.lib.subsystems.config.GenericSubsystemWithCanCoderConfig;
import first.lib.subsystems.inputs.CanCoderInputsAutoLogged;
import first.lib.subsystems.io.base.MotorIO;
import org.wpilib.framework.RobotBase;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.Util;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.util.MathUtil;

public class EndEffector extends GenericSubsystemWithCanCoder<MotorIO, CanCoderInputsAutoLogged> {

  private double pivotSetpoint;

  private static final LoggedTunableNumber pivotTestVolts = new LoggedTunableNumber("EndEffector/PivotTestVolts", 1.0);

  public EndEffector(GenericSubsystemWithCanCoderConfig config, boolean disabled) {
    super(config, disabled, new CanCoderInputsAutoLogged());
    // No neutral default (as in 336e31e): the Talon holds the last MotionMagic setpoint between commands.
    removeDefaultCommand();
    if (!disabled && RobotBase.isReal()) {
      // The CANcoder turns PIVOT_STM times per pivot turn: pick the turn nearest the stowed (minimum) angle.
      seedPositionFromAbsolute(EndEffectorConstants.MIN_ANGLE_RADIANS);
    }
  }

  @Override
  public void periodic() {
    super.periodic();

    Logger.recordOutput("EndEffector/TargetPos", pivotSetpoint);
  }

  public double getCurrentPivotPosition() {
    return getPosition();
  }

  @AutoLogOutput(key = "EndEffector/Pivot/InTolerance")
  public boolean isPivotInTolerance() {
    return MathUtil.isNear(
        pivotSetpoint, getPosition(), EndEffectorConstants.PIVOT_TOLERANCE_RADIANS);
  }

  // Normal tolerance
  public Command moveEndEffectorCommand(
      DoubleSupplier rotationsSupplier, Supplier<Integer> slotSupplier) {
    return Commands.sequence(
        this.rotatePivotCommand(rotationsSupplier, slotSupplier),
        this.waitUntilTargetPositionCommand());
  }

  // Normal tolerance
  public Command moveEndEffectorCommand(DoubleSupplier rotationsSupplier) {
    return Commands.sequence(
        this.rotatePivotCommand(rotationsSupplier), this.waitUntilTargetPositionCommand());
  }

  /**
   * One-shot: commands the clamped angle with the slot chosen when it runs; the Talon keeps the MotionMagic request
   * afterwards.
   */
  public Command rotatePivotCommand(
      DoubleSupplier rotationSupplier, Supplier<Integer> slotSupplier) {
    return Commands.runOnce(() -> {
      pivotSetpoint = Math.clamp(
          rotationSupplier.getAsDouble(),
          EndEffectorConstants.MIN_ANGLE_RADIANS,
          EndEffectorConstants.MAX_ANGLE_RADIANS);
      setMotionMagicSetpointImpl(pivotSetpoint, slotSupplier.get());
    }, this).withName("End Effector RotatePivot");
  }

  public Command rotatePivotCommand(DoubleSupplier rotationSupplier) {
    return rotatePivotCommand(rotationSupplier, () -> 0);
  }

  public Command waitUntilTargetPositionCommand() {
    return Commands.waitUntil(() -> isPivotInTolerance());
  }

  public Command pivotUP() {
    return voltageCommand(pivotTestVolts);
  }

  public Command pivotDOWN() {
    return voltageCommand(() -> -pivotTestVolts.getAsDouble());
  }

  public Command pivotSTOP() {
    return voltageCommand(() -> 0.0);
  }

  /** Set the CANcoder offset so the pivot's current (stowed) pose reads MIN_ANGLE_RADIANS. */
  public Command setPivotZero() {
    return Commands.runOnce(() -> zeroMagnetOffsetImpl(EndEffectorConstants.MIN_ANGLE_RADIANS), this);
  }

  public boolean isPivotSafe() {
    return Util.inRange(
        getPosition(),
        EndEffectorConstants.MIN_SAFE_ANGLE_RADIANS,
        EndEffectorConstants.MAX_SAFE_ANGLE_RADIANS);
  }
}
