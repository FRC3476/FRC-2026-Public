package frc.robot.subsystems.hopper;

import frc.lib.subsystems.MotorIO;
import frc.lib.subsystems.real.ServoMotorSubsystem;
import frc.lib.subsystems.real.ServoMotorSubsystemConfig;
import frc.lib.util.LoggedTunableNumber;
import org.wpilib.command2.Command;

public class Hopper extends ServoMotorSubsystem<MotorIO> {

  private final LoggedTunableNumber hopperVoltageTunable =
      new LoggedTunableNumber(getName() + "/Voltage", 10);

  public Hopper(ServoMotorSubsystemConfig config, MotorIO motorIO) {
    super(config, motorIO);
  }

  @Override
  public void periodic() {
    super.periodic();
  }

  public void hopperSTOPFunction() {
    setVoltageImpl(0);
  }

  public void hopperSTARTFunction() {
    // ToDo: Decide what voltage
    setVoltageImpl(hopperVoltageTunable.getAsDouble());
  }

  public void hopperREVFunction() {
    // ToDo: Decide what voltage
    setVoltageImpl(hopperVoltageTunable.negate().getAsDouble());
  }

  public Command hopperSTOPCommand() {
    return voltageCommand(() -> 0);
  }

  public Command hopperSTARTCommand() {
    // ToDo: Decide what voltage
    return voltageCommand(hopperVoltageTunable);
  }

  public Command hopperREVCommand() {
    // ToDo: Decide what voltage
    return voltageCommand(hopperVoltageTunable.negate());
  }

  @Override
  public LoggedTunableNumber[] getTunables() {
    return new LoggedTunableNumber[] {hopperVoltageTunable};
  }
}
