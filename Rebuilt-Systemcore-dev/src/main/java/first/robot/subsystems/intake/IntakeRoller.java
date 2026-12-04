package first.robot.subsystems.intake;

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
import first.robot.subsystems.intake.IntakeConstants.IntakeState;

public class IntakeRoller extends GenericSubsystem<MotorIO> {
  private final LoggedTunableNumber intakeRollerVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 8);

  public IntakeRoller(RobotContainer container, GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    setDefaultCommand(new StateCommand<>(IntakeState.class,
        Map.of(
            IntakeState.IDLE, stop(),
            IntakeState.STOWED, stop(),
            IntakeState.INTAKING, forward(),
            IntakeState.PUSHING_UP, stop(),
            IntakeState.PUSHING_DOWN, stop(),
            IntakeState.AGITATING, stop(),
            IntakeState.EJECTING, reverse(),
            IntakeState.DOWNSTOPPED, stop()),
        () -> container.getIntakeManager().getState()));
  }

  public Command stop() {
    return voltageCommand(() -> 0.0);
  }

  public Command forward() {
    return voltageCommand(intakeRollerVoltageTunable);
  }

  public Command reverse() {
    return voltageCommand(intakeRollerVoltageTunable.negate());
  }

  public void configureCurrentLimits(boolean autonomous) {
    if (autonomous) {
      setSupplyCurrentLimit(IntakeConstants.ROLLER_CURRENT_LIMIT_AMPS);
    }
    setSupplyCurrentLimit(IntakeConstants.AUTO_ROLLER_CURRENT_LIMIT_AMPS);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream.concat(Arrays.stream(super.getTunables()),
        Arrays.stream(new LoggedTunableNumber[] {intakeRollerVoltageTunable})).toArray(LoggedTunableNumber[]::new);
  }
}
