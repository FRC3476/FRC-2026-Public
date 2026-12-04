package frc.robot.commands;

import frc.lib.subsystems.real.FlywheelSubsystem;
import java.util.function.DoubleSupplier;
import org.wpilib.system.Timer;

/** Voltage identification and VelocityVoltage validation using the mechanism's FOC setting. */
public final class FlywheelVoltageAutoTuneCommand extends FlywheelAutoTuneCommand {
  public FlywheelVoltageAutoTuneCommand(FlywheelSubsystem<?> subsystem) {
    this(subsystem, FlywheelAutoTuneConfig.forShooterVoltage(), Timer::getMonotonicTimestamp);
  }

  public FlywheelVoltageAutoTuneCommand(
      FlywheelSubsystem<?> subsystem, FlywheelAutoTuneConfig config) {
    this(subsystem, config, Timer::getMonotonicTimestamp);
  }

  FlywheelVoltageAutoTuneCommand(
      FlywheelSubsystem<?> subsystem, FlywheelAutoTuneConfig config, DoubleSupplier clock) {
    super(subsystem, config, clock, subsystem.getVoltageTuningMode());
  }
}
