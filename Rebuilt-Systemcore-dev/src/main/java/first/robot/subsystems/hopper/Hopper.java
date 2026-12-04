package first.robot.subsystems.hopper;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Stream;
import org.wpilib.command2.Command;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.hopper.HopperConstants.HopperState;

public class Hopper extends GenericSubsystem<MotorIO> {
  private final LoggedTunableNumber hopperVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 10);

  public Hopper(RobotContainer container, GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    setDefaultCommand(new StateCommand<>(HopperState.class,
        Map.of(
            HopperState.IDLE, stop(),
            HopperState.FEEDING, forward(),
            HopperState.REVERSE, reverse(),
            HopperState.JAMMED, reverse()),
        () -> container.getHopperManager().getState()));
  }

  public Command stop() {
    return voltageCommand(() -> 0);
  }

  public Command forward() {
    return voltageCommand(hopperVoltageTunable);
  }

  public Command reverse() {
    return voltageCommand(hopperVoltageTunable.negate());
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()), Arrays.stream(new LoggedTunableNumber[] {hopperVoltageTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
