package first.robot.commands.leds;

import first.lib.util.LoggedTunableNumber;
import first.robot.subsystems.led.LedConstants;
import first.robot.field.FieldUtils;
import first.robot.RobotContainer;
import first.robot.subsystems.led.COColor;
import first.robot.subsystems.led.Led;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.RobotController;

public class DisabledLedCommand extends Command {
  private final RobotContainer container;
  private final Led led;

  private enum DISABLED_LED_STATE {
    NONE, LOW_BATTERY, DISABLED_RED, DISABLED_BLUE, DEFAULT
  }

  private DISABLED_LED_STATE defaultState = DISABLED_LED_STATE.NONE;
  private DISABLED_LED_STATE prevDefaultState = DISABLED_LED_STATE.NONE;

  private static final LoggedTunableNumber lowBatteryThreshold = new LoggedTunableNumber("LED/Low Battery Threshold",
      LedConstants.kLowBatteryThresholdVolts);

  public DisabledLedCommand(RobotContainer container) {
    this.container = container;
    led = container.getLed();
    addRequirements(led); // no requirements
  }

  @Override
  public void initialize() {
    CommandScheduler.getInstance().schedule(led.commandOff().withName("Led Off Disabled Init"));
  }

  @Override
  public void execute() {
    prevDefaultState = defaultState;

    // lowest check is highest priority
    defaultState = DISABLED_LED_STATE.DEFAULT;
    if (FieldUtils.getAlliance() == Alliance.RED
        && org.wpilib.driverstation.RobotState.isFMSAttached()) {
      defaultState = DISABLED_LED_STATE.DISABLED_RED;
    }
    if (FieldUtils.getAlliance() == Alliance.BLUE
        && org.wpilib.driverstation.RobotState.isFMSAttached()) {
      defaultState = DISABLED_LED_STATE.DISABLED_BLUE;
    }
    if (RobotController.getBatteryVoltage() < lowBatteryThreshold.get()) {
      defaultState = DISABLED_LED_STATE.LOW_BATTERY;
    }

    Logger.recordOutput("LED/Disabled/state", defaultState);
    Logger.recordOutput("LED/Disabled/prevState", prevDefaultState);

    if (defaultState != prevDefaultState) {
      switch (defaultState) {
        case LOW_BATTERY:
          CommandScheduler.getInstance()
              .schedule(
                  led.commandBlinkingState(COColor.kLowBattery, 0.125)
                      .withName("Disabled LED: " + defaultState.name()));
          break;
        case DISABLED_RED:
          CommandScheduler.getInstance()
              .schedule(
                  led.commandLarson(COColor.kRed).withName("Disabled LED: " + defaultState.name()));
          break;
        case DISABLED_BLUE:
          CommandScheduler.getInstance()
              .schedule(
                  led.commandLarson(COColor.kBlue)
                      .withName("Disabled LED: " + defaultState.name()));
          break;
        case DEFAULT:
          CommandScheduler.getInstance()
              .schedule(led.commandColorflowCO().withName("Disabled LED: " + defaultState.name()));
          break;
        default:
          CommandScheduler.getInstance()
              .schedule(led.commandOff().withName("Disabled LED default"));
          break;
      }
    }

    // if (RobotController.getBatteryVoltage() < lowBatteryThreshold.get()
    // && !(state == DISABLED_LED_STATE.LOW_BATTERY)) {
    // led.commandBlinkingState(LedState.kLowBattery, 0.125)
    // .withName(Disabled LED Low Battery")
    // .schedule();
    // state = DISABLED_LED_STATE.LOW_BATTERY;
    // return;
    // } else if (RobotController.getBatteryVoltage() < lowBatteryThreshold.get()) {
    // return;
    // } else if (state == DISABLED_LED_STATE.LOW_BATTERY) {
    // state = DISABLED_LED_STATE.NONE;
    // }

    // try {
    // // this all runs in priority order
    // if (FieldUtils.getAlliance() == Alliance.Blue
    // && DriverStation.isFMSAttached()
    // && !(state == DISABLED_LED_STATE.BLUE)) {
    // led.commandLarson(LedState.kBlue).withName("Disabled LED Blue").schedule();
    // state = DISABLED_LED_STATE.BLUE;
    // return;
    // } else if (FieldUtils.getAlliance() == Alliance.Red
    // && DriverStation.isFMSAttached()
    // && !(state == DISABLED_LED_STATE.RED)) {
    // led.commandLarson(LedState.kRed).withName("Disabled LED Red").schedule();
    // state = DISABLED_LED_STATE.RED;
    // return;
    // }
    // } catch (Exception e) {
    // System.out.println("Exception details: " + e.toString());
    // }

    // // else orange and teal
    // if (!(state == DISABLED_LED_STATE.DEFAULT)) {
    // led.commandColorflowCO().schedule();
    // state = DISABLED_LED_STATE.DEFAULT;
    // }
  }

  @Override
  public boolean isFinished() {
    return !org.wpilib.driverstation.RobotState.isDisabled();
  }

  @Override
  public void end(boolean interrupted) {
    // led.commandOff().withName("Led Off Disabled End").schedule();
  }
}
