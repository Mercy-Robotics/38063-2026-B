package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;

/**
 * Press edge and hold time for one button. A button held when the OpMode starts needs a release first. Pure Java.
 * From M1 it reads a {@link GamepadInputs} bit on the loop clock (PORT-MAP.md 15), so replay sees the same edges.
 */
@PortedFrom("skeleton:logic/control/EdgeButton.java")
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

    /** Reads one button bit ({@code GamepadInputs.A} and so on) of one pad (0 or 1) at the loop time {@code tS}. */
    public void update(GamepadInputs pads, int pad, int buttonBit, double tS) {
        update(pads.down(pad, buttonBit), tS);
    }

    public boolean pressed() {
        return pressed;
    }

    public boolean down() {
        return last;
    }

    /** Seconds held since the press (0 if up or never pressed in this OpMode). */
    public double heldFor(double nowSec) {
        return Double.isNaN(downSinceSec) ? 0.0 : nowSec - downSinceSec;
    }
}
