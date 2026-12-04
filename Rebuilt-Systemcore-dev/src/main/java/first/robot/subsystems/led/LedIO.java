package first.robot.subsystems.led;

import java.util.function.Supplier;

import first.lib.util.COColor;
import first.robot.subsystems.led.LedConstants.LedStrip;

public interface LedIO {
  class LedInputs {
  }

  default void readInputs(LedIO.LedInputs inputs) {}

  default void update(final LedIO.LedInputs inputs) {}

  default COColor getLeftCurrentState() {

    return COColor.OFF;
  }

  default COColor getRightCurrentState() {
    return COColor.OFF;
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
