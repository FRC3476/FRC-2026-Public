package frc.robot.subsystems.led;

import frc.lib.util.COColor;

public class LedConstants {

    public static final int ID = 25;
    public static final int kNonCandleLEDCount = 41;
    public static final int kCandleLEDCount = 8;
    public static final int kMaxLEDCount = kNonCandleLEDCount + kCandleLEDCount;
    public static final int kLeftLEDStartIdx = 8;
    public static final int kLeftLEDEndIdx = 28;
    public static final int kRightLEDStartIdx = 29;
    public static final int kRightLEDEndIdx = 48;

    public enum LedStrip {
        LEFT,
        RIGHT,
        BOTH
    }

    public static final double kLowBatteryThresholdVolts = 12.3;

    public static final COColor kIntakingMode = COColor.kPurple;
    public static final COColor kClimbingMode = COColor.kCOTealLed;
    public static final COColor kAutoScoring = COColor.kWhite;
}
