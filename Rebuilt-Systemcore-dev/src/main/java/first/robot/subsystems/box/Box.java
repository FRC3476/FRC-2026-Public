package first.robot.subsystems.box;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Stream;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.box.BoxConstants.BoxState;

public class Box extends GenericSubsystem<MotorIO> {
  private final LoggedTunableNumber boxVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 8);
  private final Debouncer stallDebouncer = new Debouncer(BoxConstants.STALLED_DEBOUNCE_SECONDS);

  public Box(RobotContainer container, GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    setDefaultCommand(
        new StateCommand<>(
            BoxState.class,
            Map.of(
                BoxState.NONE, voltageCommand(() -> 0),
                BoxState.STOWED, stow(),
                BoxState.PUSHING_STOW, stow(),
                BoxState.EXTEND, extend(),
                BoxState.CLIMB, climb()),
            () -> container.getBoxManager().getState()));
  }

  public Command climb() {
    return voltageCommand(() -> -12.0)
        .until(() -> getPosition() > BoxConstants.CLIMBED_POSITION_METERS + Units.inchesToMeters(0.4))
        .andThen(positionSetpointCommand(() -> BoxConstants.CLIMBED_POSITION_METERS));
  }

  public Command upVoltage() {
    return voltageCommand(() -> boxVoltageTunable.getAsDouble());
  }

  public Command downVoltage() {
    return voltageCommand(() -> -boxVoltageTunable.getAsDouble());
  }

  public Command downIgnoringLimits() {
    return voltageIgnoringLimitsCommand(() -> -8.0);
  }

  public Command extend() {
    return motionMagicSetpointCommand(() -> BoxConstants.EXTENSION_POSITION_METERS);
  }

  public Command stow() {
    return motionMagicSetpointCommand(() -> BoxConstants.STOW_POSITION_METERS);
  }

  @AutoLogOutput(key = "Box/isAtSetpoint")
  public boolean isAtSetpoint() {
    return MathUtil.isNear(getPositionSetpointUnits(), getPosition(), BoxConstants.POSITION_TOLERANCE_METERS);
  }

  public boolean isBoxStowed() {
    return MathUtil.isNear(BoxConstants.STOW_POSITION_METERS, getPosition(), Units.inchesToMeters(1));
  }

  @AutoLogOutput(key = "Box/isTopHalf")
  public boolean isBoxTopHalf() {
    return getPosition() > (BoxConstants.EXTENSION_POSITION_METERS / 2.0);
  }

  @AutoLogOutput(key = "Box/isStalled")
  public boolean isStalled() {
    return stallDebouncer
        .calculate(isMotorStalled(BoxConstants.STALLED_AMPS, BoxConstants.STALLED_VELOCITY_RADPS));
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()), Arrays.stream(new LoggedTunableNumber[] {boxVoltageTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
