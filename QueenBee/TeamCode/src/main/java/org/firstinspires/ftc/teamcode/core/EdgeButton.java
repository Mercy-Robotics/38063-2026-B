package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;

/** Press edge and hold time for one button. A button held when the OpMode starts needs a release first. */
public final class EdgeButton {
    private boolean last = true;
    private boolean pressed;
    private double downSinceSec = Double.NaN;

    public void update(boolean down, double nowSec) {
        pressed = down && !last;
        if (down && !last) {
            downSinceSec = nowSec;
        }
        if (!down) {
            downSinceSec = Double.NaN;
        }
        last = down;
    }

    /** Reads one {@code GamepadInputs} button bit of pad 0 or 1. */
    public void update(GamepadInputs pads, int pad, int buttonBit, double tS) {
        update(pads.down(pad, buttonBit), tS);
    }

    public boolean pressed() {
        return pressed;
    }

    public boolean down() {
        return last;
    }

    /** Seconds held since the press; 0 if up. */
    public double heldFor(double nowSec) {
        return Double.isNaN(downSinceSec) ? 0.0 : nowSec - downSinceSec;
    }
}
