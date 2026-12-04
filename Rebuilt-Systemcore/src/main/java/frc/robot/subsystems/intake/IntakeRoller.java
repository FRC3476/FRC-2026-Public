package frc.robot.subsystems.intake;

import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.MultiMotorRollerSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import java.util.List;
import java.util.function.Function;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.util.Units;

public class IntakeRoller extends MultiMotorRollerSubsystem {
  private final LoggedTunableNumber intakeRollerVoltageTunable =
      new LoggedTunableNumber(getName() + "/Voltage", 8);
  private final LoggedTunableNumber autoIntakeRollerVoltageTunable =
      new LoggedTunableNumber(getName() + "/AutoVoltage", 12);
  private final LoggedTunableNumber intakeRollerVelocityTunable =
      new LoggedTunableNumber(
          getName() + "/Velocity", Units.rotationsPerMinuteToRadiansPerSecond(4000));

  public IntakeRoller(
      List<MotorConfig> configs, Function<ServoMotorSubsystemConfig, MotorIO> factory) {
    super(
        "Intake Roller",
        configs,
        factory,
        IntakeConstants.kIntakeRollerStalledAmps,
        IntakeConstants.kIntakeRollerVelocityRadPS);
  }

  /** Called on mode entry, including direct teleop and subsequent autonomous runs. */
  public void configureCurrentLimits(boolean autonomous) {
    var limits = IntakeConstants.rollerCurrentLimits(autonomous);
    setCurrentLimits(limits);
    Logger.recordOutput(getName() + "/RequestedCurrentLimitProfile", autonomous ? "Auto" : "Teleop");
    Logger.recordOutput(getName() + "/RequestedSupplyCurrentLimitAmps", limits.SupplyCurrentLimit);
    Logger.recordOutput(getName() + "/RequestedStatorCurrentLimitAmps", limits.StatorCurrentLimit);
  }

  public Command intakeSTOPCommand() {
    return stopCommand();
  }

  public void intakeSTOPFunction() {
    stop();
  }

  public Command intakeFWDCommand() {
    return voltageCommand(intakeRollerVoltageTunable);
  }

  public void intakeFWDFunction() {
    if (org.wpilib.driverstation.RobotState.isAutonomous()) {
      setVoltage(autoIntakeRollerVoltageTunable.getAsDouble());
    } else {
      setVoltage(intakeRollerVoltageTunable.getAsDouble());
    }
  }

  public Command intakeFWDVelocityCommand() {
    return velocitySetpointCommand(intakeRollerVelocityTunable, 0);
  }

  public void intakeFWDVelocityFunction() {
    setVelocity(intakeRollerVelocityTunable.getAsDouble(), 0);
  }

  public Command intakeREVCommand() {
    return voltageCommand(intakeRollerVoltageTunable.negate());
  }

  public void intakeREVFunction() {
    setVoltage(intakeRollerVoltageTunable.negate().getAsDouble());
  }

  public Command intakeREVVelocityCommand() {
    return velocitySetpointCommand(intakeRollerVelocityTunable.negate(), 0);
  }

  public void intakeREVVelocityFunction() {
    setVelocity(intakeRollerVelocityTunable.negate().getAsDouble(), 0);
  }

  /** True when any individual roller motor meets the configured stall thresholds. */
  public boolean isStalled() {
    return anyStalled(
        IntakeConstants.kIntakeRollerStalledAmps, IntakeConstants.kIntakeRollerVelocityRadPS);
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {
      intakeRollerVoltageTunable, autoIntakeRollerVoltageTunable, intakeRollerVelocityTunable
    };
  }
}
