package first.robot.subsystems.climb;

import first.lib.subsystems.GenericSubsystem;
import first.lib.subsystems.config.GenericSubsystemConfig;
import first.lib.subsystems.io.base.MotorIO;
import first.lib.util.LoggedTunableNumber;
import first.robot.subsystems.climb.Climber.LimitSwitchState;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;

public class ClimbRoller extends GenericSubsystem<MotorIO> {

  private static final LoggedTunableNumber rollerVolts = new LoggedTunableNumber(
      "ClimbRoller/TunableVolts",
      1.0); // It was already set to 1.0 and used in rollerFWD and rollerRVS
  private static final LoggedTunableNumber rollerHoldingCageAmps = new LoggedTunableNumber(
      "ClimbRoller/HoldingCageAmps", ClimbConstants.ROLLER_HOLD_CAGE_AMPS);
  private static final LoggedTunableNumber rollerBackOutvolts = new LoggedTunableNumber("ClimbRoller/ScoringVolts",
      ClimbConstants.ROLLER_BACKOUT_VOLTS);

  private boolean climbing = false;

  public ClimbRoller(GenericSubsystemConfig config, boolean disabled) {
    super(config, disabled);
  }

  @Override
  public void periodic() {
    super.periodic();

    Logger.recordOutput("ClimbRoller/climbing", climbing);
    Logger.recordOutput("ClimbRoller/hasCage", hasCage());
  }

  public void setRollerVoltage(double voltage) {
    setVoltageImpl(voltage);
  }

  public Command rollerFWD() {
    return voltageCommand(rollerVolts);
  }

  public Command rollerRVS() {
    return voltageCommand(() -> -rollerVolts.getAsDouble());
  }

  public Command rollerSTOP() {
    return voltageCommand(() -> 0.0);
  }

  public Command holdCage() {
    return setTorqueCurrentFOC(rollerHoldingCageAmps);
  }

  public void setClimbing(boolean climbing) {
    this.climbing = climbing;
  }

  public boolean getClimbing() {
    return climbing;
  }

  public boolean hasCage() {
    return Climber.limitSwitchState == LimitSwitchState.LATCHED
        && climbing
        && isMotorStalled(ClimbConstants.ROLLER_STALLED_CURRENT, ClimbConstants.ROLLER_STALLED_RAD_PER_SEC);
  }
}
