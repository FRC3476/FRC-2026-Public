package first.robot.subsystems.led;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.RobotController;

import first.lib.util.COColor;
import first.lib.util.LoggedTunableNumber;
import first.robot.Robot;
import first.robot.RobotContainer;
import first.robot.RobotState;
import first.robot.gameutil.FieldUtils;
import first.robot.subsystems.led.LedConstants.LedStrip;

// ACTIVE SHIFT
// INTAKING
// AUTOMATIC SCORING
// CLIMBING
public class Led extends SubsystemBase {
  private final LedIO io;
  private static final LoggedTunableNumber LedsOn = new LoggedTunableNumber("LED/Num On", 0);

  public enum DEFAULT_LED_STATE {
    NONE, CAN_DOWN_DRIVE, CAN_DOWN_MISC, LOW_BATTERY, DISABLED_RED, DISABLED_BLUE, DEFAULT_TELEOP, DEFAULT_DISABLED, IN_AUTO, PRE_ACTIVE_SHIFT, ACTIVE_SHIFT, INTAKING, AUTOMATIC_SCORING, CLIMBING;

    // states that are set from other commands that should take precedence over the standard LED
    // states are not
    // default. All others are default.
    public boolean isDefault() {
      switch (this) {
        case NONE, CAN_DOWN_DRIVE, CAN_DOWN_MISC, LOW_BATTERY, DISABLED_RED, DISABLED_BLUE, DEFAULT_TELEOP,
            DEFAULT_DISABLED, IN_AUTO, PRE_ACTIVE_SHIFT, ACTIVE_SHIFT, INTAKING, AUTOMATIC_SCORING, CLIMBING:
          return true;
        default:
          return false;
      }
    }
  }

  private DEFAULT_LED_STATE defaultState = DEFAULT_LED_STATE.NONE;
  private DEFAULT_LED_STATE prevDefaultState = DEFAULT_LED_STATE.NONE;
  private static final LoggedTunableNumber lowBatteryThreshold = new LoggedTunableNumber("LED/Low Battery Threshold",
      LedConstants.LOW_BATTERY_THRESHOLD_VOLTS);

  public record PercentageSetpoint(double pct, COColor color) {
  }

  public Led(final LedIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    super.periodic();
    RobotState.setLeftLedState(getCurrentLeftState());
    RobotState.setRightLedState(getCurrentRightState());
    Logger.recordOutput("LED/currentCommand",
        (getCurrentCommand() == null) ? "Default" : getCurrentCommand().getName());
    Logger.recordOutput("LED/state", defaultState);
    Logger.recordOutput("LED/prevState", prevDefaultState);
    Logger.recordOutput("LED/leftColor", RobotState.getLeftLedState().toString());
    Logger.recordOutput("LED/rightColor", RobotState.getRightLedState().toString());
  }

  public COColor getCurrentLeftState() {
    return io.getLeftCurrentState();
  }

  public COColor getCurrentRightState() {
    return io.getRightCurrentState();
  }

  public int getLedsOn() {
    return (int) Math.round(LedsOn.get());
  }

  /* change runOnce to run in case we have to keep setting the LED color periodically? */
  public Command commandSolidColor(COColor state) {
    return runOnce(() -> setSolidColor(state, LedStrip.BOTH)).ignoringDisable(true).withName("LED Solid Color");
  }

  public Command commandSolidColor(COColor state, LedStrip strip) {
    return runOnce(() -> setSolidColor(state, strip)).ignoringDisable(true).withName("LED Solid Color");
  }

  public Command commandSolidColor(Supplier<COColor> state) {
    return runOnce(() -> setSolidColor(state.get())).ignoringDisable(true).withName("LED Solid Color");
  }

  public Command commandSolidColorNumLeds(COColor state, Supplier<Integer> numLeds) {
    return runOnce(() -> setSolidColorNumLeds(state, numLeds)).ignoringDisable(true)
        .withName("LED Solid Color Num Leds");
  }

  public Command commandOff() {
    return commandSolidColor(COColor.OFF).withName("Led Off");
  }

  public Command commandSetTeal() {
    return commandSolidColor(COColor.CO_TEAL_LED).withName("Led Teal");
  }

  public Command commandSetOrange() {
    return commandSolidColor(COColor.CO_ORANGE_LED).withName("Led Orange");
  }

  public Command commandSolidPattern(COColor[] states) {
    return runOnce(() -> setSolidPattern(states)).ignoringDisable(true).withName("LED Solid Pattern");
  }

  public Command commandPercentageFull(DoubleSupplier percentageFull, COColor state) {
    return runOnce(() -> setPercentageFull(percentageFull.getAsDouble(), state)).ignoringDisable(true);
  }

  public Command commandPercentageFull(Supplier<PercentageSetpoint> percentageSupplier) {
    return run(() -> setPercentageFull(percentageSupplier.get().pct, percentageSupplier.get().color))
        .ignoringDisable(true);
  }

  public Command commandBlinkingState(COColor state, double duration) {
    return this.runOnce(() -> blinkingState(state, duration, LedStrip.BOTH)).ignoringDisable(true);
  }

  public Command commandBlinkingState(COColor state, double duration, LedStrip strip) {
    return this.runOnce(() -> blinkingState(state, duration, strip)).ignoringDisable(true);
  }

  public void blinkingState(COColor state, double duration) {
    blinkingState(state, duration, LedStrip.BOTH);
  }

  public void blinkingState(COColor state, double duration, LedStrip strip) {
    this.io.blink(state, duration, strip);
  }

  public Command commandFire() {
    return this.runOnce(() -> this.io.fire()).ignoringDisable(true).withName("LED Fire");
  }

  public Command commandRainbow() {
    return this.runOnce(() -> this.io.rainbow()).ignoringDisable(true).withName("LED Rainbow");
  }

  public Command commandColorflowCO() {
    return this.runOnce(() -> this.io.colorflowCO()).ignoringDisable(true).withName("LED LarsonCO");
  }

  public Command commandLarson(COColor state) {
    return this.runOnce(() -> this.io.larson(state)).ignoringDisable(true).withName("LED Larson");
  }

  public Command commandTwinkle(COColor state, boolean off) {
    return this.runOnce(() -> this.io.twinkle(state, off)).ignoringDisable(true).withName("LED Twinkle");
  }

  private void setSolidColor(COColor state) {
    io.writePixels(state, LedStrip.BOTH);
  }

  private void setSolidColor(COColor state, LedStrip strip) {
    io.writePixels(state, strip);
  }

  private void setSolidColorNumLeds(COColor state, Supplier<Integer> numLeds) {
    Logger.recordOutput("LED/NumLeds", numLeds.get());

    io.writeNumPixels(state, numLeds);
  }

  private void setSolidPattern(COColor[] states) {
    io.writePixels(states);
  }

  public void setLedState(DEFAULT_LED_STATE state) {
    defaultState = state;
    Logger.recordOutput("LED/Force Set State", state);
  }

  public Command ledDefault(RobotContainer container, RobotState robotState) {
    return this.run(() -> {
      Logger.recordOutput("LED/StartingState", defaultState);
      Logger.recordOutput("LED/isDefault", defaultState.isDefault());
      if (defaultState.isDefault())
        prevDefaultState = defaultState;

      if (!defaultState.isDefault()) {
        if (prevDefaultState != defaultState) {
          switch (defaultState) {
            default:
              setSolidColor(COColor.OFF);
              break;
          }
          prevDefaultState = defaultState;
        }
      } else if (org.wpilib.driverstation.RobotState.isTeleopEnabled()) {
        defaultState = DEFAULT_LED_STATE.DEFAULT_TELEOP;
        Logger.recordOutput("LED/TeleopState", defaultState);
        Logger.recordOutput("LED/TeleopPrevState", prevDefaultState);
        if (container.getIntakeManager().isIntaking()) {
          defaultState = DEFAULT_LED_STATE.INTAKING;
        }

        if (defaultState != prevDefaultState) {
          // add new states and leds here
          switch (defaultState) {
            case CAN_DOWN_DRIVE:
              blinkingState(COColor.YELLOW, 0.25, LedStrip.LEFT);
              blinkingState(COColor.GREEN, 0.25, LedStrip.RIGHT);
              break;
            case CAN_DOWN_MISC:
              blinkingState(COColor.GREEN, 0.25, LedStrip.LEFT);
              blinkingState(COColor.YELLOW, 0.25, LedStrip.RIGHT);
              break;
            case INTAKING:
              setSolidColor(LedConstants.INTAKING_MODE);
              break;
            case AUTOMATIC_SCORING:
              setSolidColor(LedConstants.AUTO_SCORING);
              break;
            case CLIMBING:
              blinkingState(LedConstants.CLIMBING_MODE, 1);
              break;
            case PRE_ACTIVE_SHIFT:
              blinkingState(COColor.GREEN, 0.25);
              break;
            case ACTIVE_SHIFT:
              setSolidColor(COColor.GREEN);
              break;
            case DEFAULT_TELEOP:
              setSolidColor(COColor.CO_TEAL_LED, LedStrip.LEFT);
              setSolidColor(COColor.CO_ORANGE_LED, LedStrip.RIGHT);
              break;
            default:
              setSolidColor(COColor.OFF);
              break;
          }
        }
      } else if (org.wpilib.driverstation.RobotState.isAutonomousEnabled()) {
        defaultState = DEFAULT_LED_STATE.IN_AUTO;
        io.fire();
      } else { // Disabled
        // low battery debounce
        if (!(defaultState == DEFAULT_LED_STATE.LOW_BATTERY
            && RobotController.getBatteryVoltage() < lowBatteryThreshold.get() + 0.1)) {
          // lowest check is highest priority
          defaultState = DEFAULT_LED_STATE.DEFAULT_DISABLED;
          if (FieldUtils.getAlliance() == Alliance.RED && RobotState.isFMSAttached()) {
            defaultState = DEFAULT_LED_STATE.DISABLED_RED;
          }
          if (FieldUtils.getAlliance() == Alliance.BLUE && RobotState.isFMSAttached()) {
            defaultState = DEFAULT_LED_STATE.DISABLED_BLUE;
          }
          if (RobotController.getBatteryVoltage() < lowBatteryThreshold.get()
              && !RobotState.isFMSAttached() && !Robot.isSimulation()) {
            defaultState = DEFAULT_LED_STATE.LOW_BATTERY;
          }
        }

        Logger.recordOutput("LED/DisabledState", defaultState);
        Logger.recordOutput("LED/DisabledPrevState", prevDefaultState);

        if (defaultState != prevDefaultState) {
          switch (defaultState) {
            case LOW_BATTERY:
              blinkingState(COColor.LOW_BATTERY, 0.125);
              break;
            case DISABLED_RED:
              this.io.larson(COColor.RED);
              break;
            case DISABLED_BLUE:
              this.io.larson(COColor.BLUE);
              break;
            case DEFAULT_DISABLED:
              this.io.colorflowCO();
              break;
            default:
              setSolidColor(COColor.OFF);
              break;
          }
        }
      }
    }).ignoringDisable(true);
  }

  private void setPercentageFull(double percent, COColor state) {
    this.io.percentageFull(percent, state);
  }

  @SuppressWarnings("unused")
  private COColor[] mirror(COColor[] pixels) {
    COColor[] fullPixels = new COColor[LedConstants.MAX_LED_COUNT];

    for (int i = LedConstants.CANDLE_LED_COUNT; i < LedConstants.CANDLE_LED_COUNT
        + (LedConstants.NON_CANDLE_LED_COUNT / 2); i++) {
      fullPixels[fullPixels.length - i - 2] = pixels[i];
      fullPixels[i] = pixels[i];
    }

    return fullPixels;
  }
}
