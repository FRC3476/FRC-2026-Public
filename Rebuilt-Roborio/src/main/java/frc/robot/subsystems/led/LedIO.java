package frc.robot.subsystems.led;

import frc.lib.util.COColor;
import frc.robot.subsystems.led.LedConstants.LedStrip;
import java.util.function.Supplier;

public interface LedIO {
    class LedInputs {}

    default void readInputs(LedIO.LedInputs inputs) {}

    default void update(final LedIO.LedInputs inputs) {}

    default COColor getLeftCurrentState() {

        return COColor.kOff;
    }

    default COColor getRightCurrentState() {
        return COColor.kOff;
    }

    default void writePixels(COColor state, LedStrip strip) {}

    default void writeNumPixels(COColor state, Supplier<Integer> numLeds) {}

    default void writePixels(COColor[] states) {}

    default void blink(COColor state, double duration, LedStrip strip) {}

    default void fire() {}

    default void rainbow() {}

    default void colorflowCO() {}

    default void larson(COColor state) {}

    default void twinkle(COColor state, boolean off) {}

    public default void percentageFull(double percent, COColor state) {}
}
