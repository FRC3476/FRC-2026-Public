package first.robot.subsystems.feeder;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Stream;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.RobotContainer;
import first.robot.commands.StateCommand;
import first.robot.subsystems.feeder.FeederConstants.FeederState;

/** Mechanically linked feeder rollers with one voltage leader and one native follower. */
public class Feeder extends GenericSubsystem<MotorIO> {
  private final LoggedTunableNumber feederVoltageTunable = new LoggedTunableNumber(getName() + "/Voltage", 4);
  private final LoggedTunableNumber feederVelocityTunable =
      // A new key prevents a retained 2,750 RPM dashboard value from overriding the new default.
      new LoggedTunableNumber(getName() + "/Feed Velocity (RPM)", FeederConstants.FEED_RPM);

  public Feeder(RobotContainer container, GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
    setDefaultCommand(new StateCommand<>(FeederState.class,
        Map.of(
            FeederState.IDLE, stop(),
            FeederState.FEEDING, forward(),
            FeederState.REVERSE, reverse()),
        () -> container.getFeederManager().getState()));
  }

  @AutoLogOutput(key = "Feeder/isAtSetpoint")
  public boolean isAtSetpoint() {
    return Math.abs(getVelocitySetpointUnitsPerSecond() - getVelocity()) < FeederConstants.VELOCITY_TOLERANCE_RADPS;
  }

  public Command stop() {
    return voltageCommand(() -> 0);
  }

  public Command forward() {
    return setTorqueCurrentFOCVelocity(feederVelocityTunable);
  }

  public Command reverse() {
    return setTorqueCurrentFOCVelocity(feederVelocityTunable.negate());
  }

  public Command forwardVoltage() {
    return voltageCommand(feederVoltageTunable);
  }

  public Command reverseVoltage() {
    return voltageCommand(feederVoltageTunable.negate());
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return Stream
        .concat(Arrays.stream(super.getTunables()),
            Arrays.stream(new LoggedTunableNumber[] {feederVoltageTunable, feederVelocityTunable}))
        .toArray(LoggedTunableNumber[]::new);
  }
}
