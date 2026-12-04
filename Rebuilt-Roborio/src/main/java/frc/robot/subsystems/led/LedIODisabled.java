package frc.robot.subsystems.led;

import frc.lib.util.COColor;
import frc.robot.subsystems.led.LedConstants.LedStrip;
import java.util.function.Supplier;

public class LedIODisabled implements LedIO {

    public COColor getLeftCurrentState() {
        return COColor.kOff;
    }

    public COColor getRightCurrentState() {
        return COColor.kOff;
    }

    @Override
    public void writePixels(COColor state, LedStrip strip) {
        // NO OP
    }

    @Override
    public void writeNumPixels(COColor state, Supplier<Integer> numLeds) {
        // NO OP
    }

    @Override
    public void fire() {
        // NO OP
    }

    @Override
    public void larson(COColor state) {
        // NO OP
    }

    @Override
    public void colorflowCO() {
        // NO OP
    }

    @Override
    public void twinkle(COColor state, boolean off) {
        // NO OP
    }

    @Override
    public void rainbow() {
        // NO OP
    }

    @Override
    public void blink(COColor state, double duration, LedStrip strip) {
        // NO OP
    }

    @Override
    public void percentageFull(double percent, COColor state) {
        // NO OP
    }
}
