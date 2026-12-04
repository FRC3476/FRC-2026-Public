package first.robot.subsystems.led;

import first.lib.util.COColor;

public class LedConstants {

  public static final int ID = 25;
  public static final int NON_CANDLE_LED_COUNT = 41;
  public static final int CANDLE_LED_COUNT = 8;
  public static final int MAX_LED_COUNT = NON_CANDLE_LED_COUNT + CANDLE_LED_COUNT;
  public static final int LEFT_LED_START_IDX = 8;
  public static final int LEFT_LED_END_IDX = 28;
  public static final int RIGHT_LED_START_IDX = 29;
  public static final int RIGHT_LED_END_IDX = 48;

  public enum LedStrip {
    LEFT, RIGHT, BOTH
  }

  public static final double LOW_BATTERY_THRESHOLD_VOLTS = 12.3;

  public static final COColor INTAKING_MODE = COColor.PURPLE;
  public static final COColor CLIMBING_MODE = COColor.CO_TEAL_LED;
  public static final COColor AUTO_SCORING = COColor.WHITE;
}
