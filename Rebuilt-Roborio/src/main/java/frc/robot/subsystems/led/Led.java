package frc.robot.subsystems.led;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.util.COColor;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.HubStateTracker;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.game_util.FieldUtils;
import frc.robot.subsystems.led.LedConstants.LedStrip;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

// ACTIVE SHIFT
// INTAKING
// AUTOMATIC SCORING
// CLIMBING
public class Led extends SubsystemBase {
    private final LedIO io;
    private final RobotState state;
    private static final LoggedTunableNumber LedsOn = new LoggedTunableNumber("LED/Num On", 0);

    public enum DEFAULT_LED_STATE {
        NONE,
        CAN_DOWN_DRIVE,
        CAN_DOWN_MISC,
        LOW_BATTERY,
        DISABLED_RED,
        DISABLED_BLUE,
        DEFAULT_TELEOP,
        DEFAULT_DISABLED,
        IN_AUTO,
        PRE_ACTIVE_SHIFT,
        ACTIVE_SHIFT,
        INTAKING,
        AUTOMATIC_SCORING,
        CLIMBING;

        // states that are set from other commands that should take precedence over the standard LED states are not
        // default. All others are default.
        public boolean isDefault() {
            switch (this) {
                case NONE,
                        CAN_DOWN_DRIVE,
                        CAN_DOWN_MISC,
                        LOW_BATTERY,
                        DISABLED_RED,
                        DISABLED_BLUE,
                        DEFAULT_TELEOP,
                        DEFAULT_DISABLED,
                        IN_AUTO,
                        PRE_ACTIVE_SHIFT,
                        ACTIVE_SHIFT,
                        INTAKING,
                        AUTOMATIC_SCORING,
                        CLIMBING:
                    return true;
                default:
                    return false;
            }
        }
    }

    private DEFAULT_LED_STATE defaultState = DEFAULT_LED_STATE.NONE;
    private DEFAULT_LED_STATE prevDefaultState = DEFAULT_LED_STATE.NONE;
    private static final LoggedTunableNumber lowBatteryThreshold =
            new LoggedTunableNumber("LED/Low Battery Threshold", LedConstants.kLowBatteryThresholdVolts);

    public record PercentageSetpoint(double pct, COColor color) {}

    public Led(final LedIO io, RobotState state) {
        this.io = io;
        this.state = state;
    }

    @Override
    public void periodic() {
        super.periodic();
        RobotState.setLeftLedState(getCurrentLeftState());
        RobotState.setRightLedState(getCurrentRightState());
        Logger.recordOutput(
                "LED/currentCommand",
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
        return runOnce(() -> setSolidColor(state, LedStrip.BOTH))
                .ignoringDisable(true)
                .withName("LED Solid Color");
    }

    public Command commandSolidColor(COColor state, LedStrip strip) {
        return runOnce(() -> setSolidColor(state, strip)).ignoringDisable(true).withName("LED Solid Color");
    }

    public Command commandSolidColor(Supplier<COColor> state) {
        return runOnce(() -> setSolidColor(state.get())).ignoringDisable(true).withName("LED Solid Color");
    }

    public Command commandSolidColorNumLeds(COColor state, Supplier<Integer> numLeds) {
        return runOnce(() -> setSolidColorNumLeds(state, numLeds))
                .ignoringDisable(true)
                .withName("LED Solid Color Num Leds");
    }

    public Command commandOff() {
        return commandSolidColor(COColor.kOff).withName("Led Off");
    }

    public Command commandSetTeal() {
        return commandSolidColor(COColor.kCOTealLed).withName("Led Teal");
    }

    public Command commandSetOrange() {
        return commandSolidColor(COColor.kCOOrangeLed).withName("Led Orange");
    }

    public Command commandSolidPattern(COColor[] states) {
        return runOnce(() -> setSolidPattern(states)).ignoringDisable(true).withName("LED Solid Pattern");
    }

    public Command commandPercentageFull(DoubleSupplier percentageFull, COColor state) {
        return runOnce(() -> setPercentageFull(percentageFull.getAsDouble(), state))
                .ignoringDisable(true);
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
        return this.runOnce(() -> this.io.twinkle(state, off))
                .ignoringDisable(true)
                .withName("LED Twinkle");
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
                    if (defaultState.isDefault()) prevDefaultState = defaultState;

                    if (!defaultState.isDefault()) {
                        if (prevDefaultState != defaultState) {
                            switch (defaultState) {
                                default:
                                    setSolidColor(COColor.kOff);
                                    break;
                            }
                            prevDefaultState = defaultState;
                        }
                    } else if (DriverStation.isTeleopEnabled()) {
                        defaultState = DEFAULT_LED_STATE.DEFAULT_TELEOP;
                        Logger.recordOutput("LED/TeleopState", defaultState);
                        Logger.recordOutput("LED/TeleopPrevState", prevDefaultState);
                        if (container.getIntakeManager().isIntaking()) {
                            defaultState = DEFAULT_LED_STATE.INTAKING;
                        }
                        Optional<Double> untilActive = HubStateTracker.getUntilNextActive();
                        boolean active = HubStateTracker.isActiveShift(HubStateTracker.currentShift);
                        // if (untilActive.isPresent()) {
                        //     if (untilActive.get() < 3) {
                        //         defaultState = DEFAULT_LED_STATE.PRE_ACTIVE_SHIFT;
                        //     }
                        // }
                        // if (active) {
                        //     defaultState = DEFAULT_LED_STATE.ACTIVE_SHIFT;
                        // }
                        // TODO: Uncomment/adjust/create after these get implemented
                        // if(robotState.autoScoring()){
                        //   defaultState = DEFAULT_LED_STATE.AUTOMATIC_SCORING;
                        // }
                        // if(container.getClimber().something){
                        //   defaultState = DEFAULT_LED_STATE.CLIMBING;
                        // }

                        if (defaultState != prevDefaultState) {
                            // add new states and leds here
                            switch (defaultState) {
                                case CAN_DOWN_DRIVE:
                                    blinkingState(COColor.kYellow, 0.25, LedStrip.LEFT);
                                    blinkingState(COColor.kGreen, 0.25, LedStrip.RIGHT);
                                    break;
                                case CAN_DOWN_MISC:
                                    blinkingState(COColor.kGreen, 0.25, LedStrip.LEFT);
                                    blinkingState(COColor.kYellow, 0.25, LedStrip.RIGHT);
                                    break;
                                case INTAKING:
                                    setSolidColor(LedConstants.kIntakingMode);
                                    break;
                                case AUTOMATIC_SCORING:
                                    setSolidColor(LedConstants.kAutoScoring);
                                    break;
                                case CLIMBING:
                                    blinkingState(LedConstants.kClimbingMode, 1);
                                    break;
                                case PRE_ACTIVE_SHIFT:
                                    blinkingState(COColor.kGreen, 0.25);
                                    break;
                                case ACTIVE_SHIFT:
                                    setSolidColor(COColor.kGreen);
                                    break;
                                case DEFAULT_TELEOP:
                                    setSolidColor(COColor.kCOTealLed, LedStrip.LEFT);
                                    setSolidColor(COColor.kCOOrangeLed, LedStrip.RIGHT);
                                    break;
                                default:
                                    setSolidColor(COColor.kOff);
                                    break;
                            }
                        }
                    } else if (DriverStation.isAutonomousEnabled()) {
                        defaultState = DEFAULT_LED_STATE.IN_AUTO;
                        io.fire();
                    } else { // Disabled
                        // low battery debounce
                        if (!(defaultState == DEFAULT_LED_STATE.LOW_BATTERY
                                && RobotController.getBatteryVoltage() < lowBatteryThreshold.get() + 0.1)) {
                            // lowest check is highest priority
                            defaultState = DEFAULT_LED_STATE.DEFAULT_DISABLED;
                            if (FieldUtils.getAlliance() == Alliance.Red && DriverStation.isFMSAttached()) {
                                defaultState = DEFAULT_LED_STATE.DISABLED_RED;
                            }
                            if (FieldUtils.getAlliance() == Alliance.Blue && DriverStation.isFMSAttached()) {
                                defaultState = DEFAULT_LED_STATE.DISABLED_BLUE;
                            }
                            if (RobotController.getBatteryVoltage() < lowBatteryThreshold.get()
                                    && !DriverStation.isFMSAttached()
                                    && !Robot.isSimulation()) {
                                defaultState = DEFAULT_LED_STATE.LOW_BATTERY;
                            }
                        }

                        Logger.recordOutput("LED/DisabledState", defaultState);
                        Logger.recordOutput("LED/DisabledPrevState", prevDefaultState);

                        if (defaultState != prevDefaultState) {
                            switch (defaultState) {
                                case LOW_BATTERY:
                                    blinkingState(COColor.kLowBattery, 0.125);
                                    break;
                                case DISABLED_RED:
                                    this.io.larson(COColor.kRed);
                                    break;
                                case DISABLED_BLUE:
                                    this.io.larson(COColor.kBlue);
                                    break;
                                case DEFAULT_DISABLED:
                                    this.io.colorflowCO();
                                    break;
                                default:
                                    setSolidColor(COColor.kOff);
                                    break;
                            }
                        }
                    }
                })
                .ignoringDisable(true);
    }

    private void setPercentageFull(double percent, COColor state) {
        this.io.percentageFull(percent, state);
    }

    @SuppressWarnings("unused")
    private COColor[] mirror(COColor[] pixels) {
        COColor[] fullPixels = new COColor[LedConstants.kMaxLEDCount];

        for (int i = LedConstants.kCandleLEDCount;
                i < LedConstants.kCandleLEDCount + (LedConstants.kNonCandleLEDCount / 2);
                i++) {
            fullPixels[fullPixels.length - i - 2] = pixels[i];
            fullPixels[i] = pixels[i];
        }

        return fullPixels;
    }
}
