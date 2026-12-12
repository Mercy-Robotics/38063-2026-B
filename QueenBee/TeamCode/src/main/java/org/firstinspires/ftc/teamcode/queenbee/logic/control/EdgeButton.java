package org.firstinspires.ftc.teamcode.queenbee.logic.control;

/** Press edge and hold time for one button. A button held when the OpMode starts needs a release first. Pure Java. */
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
