package first.robot.subsystems.led;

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

import first.config.ConfigConstants;
import first.lib.util.COColor;
import first.lib.util.CTREUtil;
import first.lib.util.LoggedTunableNumber;
import first.robot.subsystems.led.LedConstants.LedStrip;

import java.util.function.Supplier;

public class LedIOStandard implements LedIO {
  private final CANdle candle;
  private COColor currentLeftState = COColor.CO_ORANGE_PURE;
  private COColor currentRightState = COColor.CO_ORANGE_PURE;

  public LedIOStandard() {
    candle = new CANdle(LedConstants.ID, ConfigConstants.ROBOT_CONFIG.s0CANBus().bus());
    LEDConfigs ledConfigs = new LEDConfigs().withBrightnessScalar(.2).withStripType(StripTypeValue.GRB);
    CANdleConfiguration candleConfiguration = new CANdleConfiguration().withLED(ledConfigs);
    CTREUtil.tryUntilOK(() -> candle.getConfigurator().apply(candleConfiguration), candle.getDeviceID());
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
    currentLeftState = COColor.OFF;
    candle.setControl(
        new SolidColor(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withColor(COColor.OFF
            .getRGBW()));
    candle.setControl(new EmptyAnimation(0));
    candle.setControl(new EmptyAnimation(2));
    candle.setControl(new EmptyAnimation(4));
    candle.setControl(new EmptyAnimation(6));
  }

  private void clearRight() {
    currentRightState = COColor.OFF;
    candle.setControl(
        new SolidColor(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX).withColor(COColor.OFF
            .getRGBW()));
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
        candle.setControl(
            new SolidColor(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withColor(state.getRGBW()));
        break;
      case RIGHT:
        clearRight();
        currentRightState = state;
        candle.setControl(
            new SolidColor(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX).withColor(state
                .getRGBW()));
        break;
      case BOTH:
        clearLeds();
        currentLeftState = state;
        currentRightState = state;
        candle.setControl(
            new SolidColor(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withColor(state.getRGBW()));
        candle.setControl(
            new SolidColor(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX).withColor(state
                .getRGBW()));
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
    candle.setControl(new SolidColor(numLeds.get(), LedConstants.MAX_LED_COUNT).withColor(COColor.OFF.getRGBW()));
  }

  private static final LoggedTunableNumber fireSparking = new LoggedTunableNumber("LED/Fire Sparking", 0.2);
  private static final LoggedTunableNumber fireCooling = new LoggedTunableNumber("LED/Fire Cooling", 0.35);
  private static final LoggedTunableNumber fireFrameRate = new LoggedTunableNumber("LED/Fire Frame Rate", 60);

  @Override
  public void fire() {
    clearLeds();
    currentLeftState = COColor.RUST;
    currentRightState = currentLeftState;
    candle.setControl(
        new FireAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withSparking(fireSparking
            .get())
            .withCooling(fireCooling.get()).withFrameRate(fireFrameRate.get()).withSlot(0));
    candle.setControl(new FireAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX)
        .withSparking(fireSparking.get()).withCooling(fireCooling.get()).withFrameRate(fireFrameRate.get())
        .withDirection(AnimationDirectionValue.Backward).withSlot(1));
  }

  private static final LoggedTunableNumber larsonBounceMode = new LoggedTunableNumber("LED/Larson Mode", 2);
  private static final LoggedTunableNumber larsonSize = new LoggedTunableNumber("LED/Larson Size", 5);
  private static final LoggedTunableNumber larsonFrameRate = new LoggedTunableNumber("LED/Larson Frame Rate", 30);

  @Override
  public void larson(COColor state) {
    clearLeds();
    currentLeftState = state;
    currentRightState = state;
    candle.setControl(new LarsonAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX)
        .withBounceMode((int) larsonBounceMode.get() == 0
            ? LarsonBounceValue.Front
            : ((int) larsonBounceMode.get() == 1 ? LarsonBounceValue.Center : LarsonBounceValue.Back))
        .withColor(state.getRGBW()).withFrameRate(larsonFrameRate.get()).withSize((int) larsonSize.get()).withSlot(0));
    candle.setControl(new LarsonAnimation(LedConstants.RIGHT_LED_END_IDX, LedConstants.RIGHT_LED_START_IDX)
        .withBounceMode((int) larsonBounceMode.get() == 0
            ? LarsonBounceValue.Front
            : ((int) larsonBounceMode.get() == 1 ? LarsonBounceValue.Center : LarsonBounceValue.Back))
        .withColor(state.getRGBW()).withFrameRate(larsonFrameRate.get()).withSize((int) larsonSize.get()).withSlot(1));
  }

  private static final LoggedTunableNumber colorflowFrameRate = new LoggedTunableNumber("LED/Colorflow Frame Rate", 30);

  @Override
  public void colorflowCO() {
    clearLeds();
    currentLeftState = COColor.CO_TEAL_LED;
    currentRightState = currentLeftState;
    int leftMid = (LedConstants.LEFT_LED_START_IDX + LedConstants.LEFT_LED_END_IDX) / 2;
    int rightMid = (LedConstants.RIGHT_LED_START_IDX + LedConstants.RIGHT_LED_END_IDX) / 2;
    candle.setControl(
        new ColorFlowAnimation(LedConstants.LEFT_LED_START_IDX, leftMid).withColor(COColor.CO_TEAL_LED.getRGBW())
            .withFrameRate(colorflowFrameRate.get()).withDirection(AnimationDirectionValue.Forward).withSlot(0));
    candle.setControl(
        new ColorFlowAnimation(LedConstants.RIGHT_LED_START_IDX, rightMid).withColor(COColor.CO_ORANGE_LED.getRGBW())
            .withFrameRate(colorflowFrameRate.get()).withDirection(AnimationDirectionValue.Forward).withSlot(1));
    candle.setControl(
        new ColorFlowAnimation(leftMid + 1, LedConstants.LEFT_LED_END_IDX).withColor(COColor.CO_ORANGE_LED.getRGBW())
            .withFrameRate(colorflowFrameRate.get()).withDirection(AnimationDirectionValue.Backward).withSlot(2));
    candle.setControl(
        new ColorFlowAnimation(rightMid + 1, LedConstants.RIGHT_LED_END_IDX).withColor(COColor.CO_TEAL_LED.getRGBW())
            .withFrameRate(colorflowFrameRate.get()).withDirection(AnimationDirectionValue.Backward).withSlot(3));
  }

  private static final LoggedTunableNumber twinkleMax = new LoggedTunableNumber("LED/Twinkle Max", 1);
  private static final LoggedTunableNumber twinkleFrameRate = new LoggedTunableNumber("LED/Twinkle Frame Rate", 30);

  @Override
  public void twinkle(COColor state, boolean off) {
    clearLeds();
    currentLeftState = state;
    currentRightState = state;
    candle.setControl(off
        ? new TwinkleAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withColor(state
            .getRGBW())
            .withFrameRate(twinkleFrameRate.get()).withMaxLEDsOnProportion(twinkleMax.get()).withSlot(0)
        : new TwinkleOffAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withColor(state
            .getRGBW())
            .withFrameRate(twinkleFrameRate.get()).withMaxLEDsOnProportion(twinkleMax.get()).withSlot(0));
    candle.setControl(off
        ? new TwinkleAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX).withColor(state
            .getRGBW())
            .withFrameRate(twinkleFrameRate.get()).withMaxLEDsOnProportion(twinkleMax.get()).withSlot(1)
        : new TwinkleOffAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX)
            .withColor(state.getRGBW()).withFrameRate(twinkleFrameRate.get()).withMaxLEDsOnProportion(twinkleMax.get())
            .withSlot(1));
  }

  @Override
  public void rainbow() {
    clearLeds();

    currentLeftState = COColor.RAINBOW_REPRESENTATION;
    currentRightState = currentLeftState;
    candle.setControl(new RainbowAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX).withSlot(0));
    candle.setControl(new RainbowAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX)
        .withDirection(AnimationDirectionValue.Backward).withSlot(1));
  }

  @Override
  public void blink(COColor state, double duration, LedStrip strip) {
    switch (strip) {
      case LEFT:
        clearLeft();
        currentLeftState = state;
        candle.setControl(new StrobeAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX)
            .withColor(state.getRGBW()).withFrameRate(1 / duration).withSlot(0));
        break;
      case RIGHT:
        clearRight();
        currentRightState = state;
        candle.setControl(new StrobeAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX)
            .withColor(state.getRGBW()).withFrameRate(1 / duration).withSlot(1));
        break;
      case BOTH:
        clearLeds();
        currentRightState = state;
        currentLeftState = state;
        candle.setControl(new StrobeAnimation(LedConstants.LEFT_LED_START_IDX, LedConstants.LEFT_LED_END_IDX)
            .withColor(state.getRGBW()).withFrameRate(1 / duration).withSlot(0));
        candle.setControl(new StrobeAnimation(LedConstants.RIGHT_LED_START_IDX, LedConstants.RIGHT_LED_END_IDX)
            .withColor(state.getRGBW()).withFrameRate(1 / duration).withSlot(1));
        break;
    }
  }

  @Override
  public void percentageFull(double percent, COColor state) {
    clearLeds();
    currentLeftState = state;
    currentRightState = state;
    int leftStart = LedConstants.LEFT_LED_START_IDX;
    int rightEnd = LedConstants.RIGHT_LED_END_IDX;
    double leftEnd = leftStart + (LedConstants.LEFT_LED_END_IDX - LedConstants.LEFT_LED_START_IDX + 1) * (percent) - 1;
    double rightStart = rightEnd - (LedConstants.RIGHT_LED_END_IDX - LedConstants.RIGHT_LED_START_IDX + 1) * (percent)
        + 1;

    candle.setControl(new SolidColor(leftStart, (int) Math.round(leftEnd)).withColor(state.getRGBW()));
    candle.setControl(new SolidColor((int) Math.round(rightStart), rightEnd).withColor(state.getRGBW()));
  }
}
