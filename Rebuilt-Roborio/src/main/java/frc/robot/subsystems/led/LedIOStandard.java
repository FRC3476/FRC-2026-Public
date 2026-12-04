package frc.robot.subsystems.led;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.LEDConfigs;
import com.ctre.phoenix6.controls.ColorFlowAnimation;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.FireAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.controls.TwinkleAnimation;
import com.ctre.phoenix6.controls.TwinkleOffAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.AnimationDirectionValue;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.StripTypeValue;
import frc.config.ConfigConstants;
import frc.lib.util.COColor;
import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.PhoenixUtil;
import frc.robot.subsystems.led.LedConstants.LedStrip;
import java.util.function.Supplier;

public class LedIOStandard implements LedIO {
    private final CANdle candle;
    private COColor currentLeftState = COColor.kCOOrangePure;
    private COColor currentRightState = COColor.kCOOrangePure;

    private COColor[] currentPixels = new COColor[LedConstants.kCandleLEDCount + LedConstants.kNonCandleLEDCount];

    public LedIOStandard() {
        candle = new CANdle(LedConstants.ID, ConfigConstants.ROBOT_CONFIG.miscCANBus());
        LEDConfigs ledConfigs = new LEDConfigs().withBrightnessScalar(.2).withStripType(StripTypeValue.GRB);
        CANdleConfiguration candleConfiguration = new CANdleConfiguration().withLED(ledConfigs);
        PhoenixUtil.tryUntilOk(5, () -> candle.getConfigurator().apply(candleConfiguration));
    }

    public COColor getLeftCurrentState() {
        return currentLeftState;
    }

    public COColor getRightCurrentState() {

        return currentRightState;
    }

    private void clearLeds() {
        clearLeft();
        clearRight();
    }

    private void clearLeft() {
        currentLeftState = COColor.kOff;
        candle.setControl(new SolidColor(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                .withColor(COColor.kOff.getRGBW()));
        candle.setControl(new EmptyAnimation(0));
        candle.setControl(new EmptyAnimation(2));
        candle.setControl(new EmptyAnimation(4));
        candle.setControl(new EmptyAnimation(6));
    }

    private void clearRight() {
        currentRightState = COColor.kOff;
        candle.setControl(new SolidColor(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                .withColor(COColor.kOff.getRGBW()));
        candle.setControl(new EmptyAnimation(1));
        candle.setControl(new EmptyAnimation(3));
        candle.setControl(new EmptyAnimation(5));
        candle.setControl(new EmptyAnimation(7));
    }

    @Override
    public void writePixels(COColor state, LedStrip strip) {

        switch (strip) {
            case LEFT:
                clearLeft();
                currentLeftState = state;
                candle.setControl(new SolidColor(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                        .withColor(state.getRGBW()));
                break;
            case RIGHT:
                clearRight();
                currentRightState = state;
                candle.setControl(new SolidColor(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                        .withColor(state.getRGBW()));
                break;
            case BOTH:
                clearLeds();
                currentLeftState = state;
                currentRightState = state;
                candle.setControl(new SolidColor(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                        .withColor(state.getRGBW()));
                candle.setControl(new SolidColor(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                        .withColor(state.getRGBW()));
                break;
        }
    }

    @Override
    public void writeNumPixels(COColor state, Supplier<Integer> numLeds) {
        clearLeds();
        currentLeftState = state;
        currentRightState = state;
        candle.setControl(new EmptyAnimation(0));
        candle.setControl(new SolidColor(0, numLeds.get()).withColor(state.getRGBW()));
        candle.setControl(new SolidColor(numLeds.get(), LedConstants.kMaxLEDCount).withColor(COColor.kOff.getRGBW()));
    }

    private static final LoggedTunableNumber fireSparking = new LoggedTunableNumber("LED/Fire Sparking", 0.2);
    private static final LoggedTunableNumber fireCooling = new LoggedTunableNumber("LED/Fire Cooling", 0.35);
    private static final LoggedTunableNumber fireFrameRate = new LoggedTunableNumber("LED/Fire Frame Rate", 60);

    @Override
    public void fire() {
        clearLeds();
        currentLeftState = COColor.kRust;
        currentRightState = currentLeftState;
        candle.setControl(new FireAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                .withSparking(fireSparking.get())
                .withCooling(fireCooling.get())
                .withFrameRate(fireFrameRate.get())
                .withSlot(0));
        candle.setControl(new FireAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                .withSparking(fireSparking.get())
                .withCooling(fireCooling.get())
                .withFrameRate(fireFrameRate.get())
                .withDirection(AnimationDirectionValue.Backward)
                .withSlot(1));
    }

    private static final LoggedTunableNumber larsonBounceMode = new LoggedTunableNumber("LED/Larson Mode", 2);
    private static final LoggedTunableNumber larsonSize = new LoggedTunableNumber("LED/Larson Size", 5);
    private static final LoggedTunableNumber larsonFrameRate = new LoggedTunableNumber("LED/Larson Frame Rate", 30);

    @Override
    public void larson(COColor state) {
        clearLeds();
        currentLeftState = state;
        currentRightState = state;
        candle.setControl(new LarsonAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                .withBounceMode(
                        (int) larsonBounceMode.get() == 0
                                ? LarsonBounceValue.Front
                                : ((int) larsonBounceMode.get() == 1
                                        ? LarsonBounceValue.Center
                                        : LarsonBounceValue.Back))
                .withColor(state.getRGBW())
                .withFrameRate(larsonFrameRate.get())
                .withSize((int) larsonSize.get())
                .withSlot(0));
        candle.setControl(new LarsonAnimation(LedConstants.kRightLEDEndIdx, LedConstants.kRightLEDStartIdx)
                .withBounceMode(
                        (int) larsonBounceMode.get() == 0
                                ? LarsonBounceValue.Front
                                : ((int) larsonBounceMode.get() == 1
                                        ? LarsonBounceValue.Center
                                        : LarsonBounceValue.Back))
                .withColor(state.getRGBW())
                .withFrameRate(larsonFrameRate.get())
                .withSize((int) larsonSize.get())
                .withSlot(1));
    }

    private static final LoggedTunableNumber colorflowFrameRate =
            new LoggedTunableNumber("LED/Colorflow Frame Rate", 30);

    @Override
    public void colorflowCO() {
        clearLeds();
        currentLeftState = COColor.kCOTealLed;
        currentRightState = currentLeftState;
        int leftMid = (LedConstants.kLeftLEDStartIdx + LedConstants.kLeftLEDEndIdx) / 2;
        int rightMid = (LedConstants.kRightLEDStartIdx + LedConstants.kRightLEDEndIdx) / 2;
        candle.setControl(new ColorFlowAnimation(LedConstants.kLeftLEDStartIdx, leftMid)
                .withColor(COColor.kCOTealLed.getRGBW())
                .withFrameRate(colorflowFrameRate.get())
                .withDirection(AnimationDirectionValue.Forward)
                .withSlot(0));
        candle.setControl(new ColorFlowAnimation(LedConstants.kRightLEDStartIdx, rightMid)
                .withColor(COColor.kCOOrangeLed.getRGBW())
                .withFrameRate(colorflowFrameRate.get())
                .withDirection(AnimationDirectionValue.Forward)
                .withSlot(1));
        candle.setControl(new ColorFlowAnimation(leftMid + 1, LedConstants.kLeftLEDEndIdx)
                .withColor(COColor.kCOOrangeLed.getRGBW())
                .withFrameRate(colorflowFrameRate.get())
                .withDirection(AnimationDirectionValue.Backward)
                .withSlot(2));
        candle.setControl(new ColorFlowAnimation(rightMid + 1, LedConstants.kRightLEDEndIdx)
                .withColor(COColor.kCOTealLed.getRGBW())
                .withFrameRate(colorflowFrameRate.get())
                .withDirection(AnimationDirectionValue.Backward)
                .withSlot(3));
    }

    private static final LoggedTunableNumber twinkleMax = new LoggedTunableNumber("LED/Twinkle Max", 1);
    private static final LoggedTunableNumber twinkleFrameRate = new LoggedTunableNumber("LED/Twinkle Frame Rate", 30);

    @Override
    public void twinkle(COColor state, boolean off) {
        clearLeds();
        currentLeftState = state;
        currentRightState = state;
        candle.setControl(
                off
                        ? new TwinkleAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                                .withColor(state.getRGBW())
                                .withFrameRate(twinkleFrameRate.get())
                                .withMaxLEDsOnProportion(twinkleMax.get())
                                .withSlot(0)
                        : new TwinkleOffAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                                .withColor(state.getRGBW())
                                .withFrameRate(twinkleFrameRate.get())
                                .withMaxLEDsOnProportion(twinkleMax.get())
                                .withSlot(0));
        candle.setControl(
                off
                        ? new TwinkleAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                                .withColor(state.getRGBW())
                                .withFrameRate(twinkleFrameRate.get())
                                .withMaxLEDsOnProportion(twinkleMax.get())
                                .withSlot(1)
                        : new TwinkleOffAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                                .withColor(state.getRGBW())
                                .withFrameRate(twinkleFrameRate.get())
                                .withMaxLEDsOnProportion(twinkleMax.get())
                                .withSlot(1));
    }

    @Override
    public void rainbow() {
        clearLeds();

        currentLeftState = COColor.kRainbowRepresentation;
        currentRightState = currentLeftState;
        candle.setControl(new RainbowAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx).withSlot(0));
        candle.setControl(new RainbowAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                .withDirection(AnimationDirectionValue.Backward)
                .withSlot(1));
    }

    @Override
    public void blink(COColor state, double duration, LedStrip strip) {
        switch (strip) {
            case LEFT:
                clearLeft();
                currentLeftState = state;
                candle.setControl(new StrobeAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                        .withColor(state.getRGBW())
                        .withFrameRate(1 / duration)
                        .withSlot(0));
                break;
            case RIGHT:
                clearRight();
                currentRightState = state;
                candle.setControl(new StrobeAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                        .withColor(state.getRGBW())
                        .withFrameRate(1 / duration)
                        .withSlot(1));
                break;
            case BOTH:
                clearLeds();
                currentRightState = state;
                currentLeftState = state;
                candle.setControl(new StrobeAnimation(LedConstants.kLeftLEDStartIdx, LedConstants.kLeftLEDEndIdx)
                        .withColor(state.getRGBW())
                        .withFrameRate(1 / duration)
                        .withSlot(0));
                candle.setControl(new StrobeAnimation(LedConstants.kRightLEDStartIdx, LedConstants.kRightLEDEndIdx)
                        .withColor(state.getRGBW())
                        .withFrameRate(1 / duration)
                        .withSlot(1));
                break;
        }
    }

    @Override
    public void percentageFull(double percent, COColor state) {
        clearLeds();
        currentLeftState = state;
        currentRightState = state;
        int leftStart = LedConstants.kLeftLEDStartIdx;
        int rightEnd = LedConstants.kRightLEDEndIdx;
        double leftEnd = leftStart + (LedConstants.kLeftLEDEndIdx - LedConstants.kLeftLEDStartIdx + 1) * (percent) - 1;
        double rightStart =
                rightEnd - (LedConstants.kRightLEDEndIdx - LedConstants.kRightLEDStartIdx + 1) * (percent) + 1;

        candle.setControl(new SolidColor(leftStart, (int) Math.round(leftEnd)).withColor(state.getRGBW()));
        candle.setControl(new SolidColor((int) Math.round(rightStart), rightEnd).withColor(state.getRGBW()));
    }
}
