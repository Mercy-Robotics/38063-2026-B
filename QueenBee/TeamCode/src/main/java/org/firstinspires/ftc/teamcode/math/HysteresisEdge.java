package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * A present / absent flag from a distance with hysteresis and a debounce time: on below {@code onBelow}, off above
 * {@code offAbove}, and the change must hold for {@code debounceSec}. Reports rising and falling edges once.
 */
@PortedFrom("skeleton:logic/sensing/HysteresisEdge.java")
public final class HysteresisEdge {
    private final double onBelow;
    private final double offAbove;
    private final double debounceSec;
    private boolean state;
    private boolean seeded;
    private double pendingSinceSec = Double.NaN;
    private boolean rose;
    private boolean fell;
    private double sinceSec;

    public HysteresisEdge(double onBelow, double offAbove, double debounceSec) {
        this.onBelow = onBelow;
        this.offAbove = offAbove;
        this.debounceSec = debounceSec;
    }

    /** Feeds one reading. The first reading seeds the state with no edge (a pre-load resting on S1 is not a new pass). */
    public void update(double value, double nowSec) {
        rose = false;
        fell = false;
        boolean want;
        if (Double.isNaN(value)) {
            want = state;
        } else if (state) {
            want = value <= offAbove;
        } else {
            want = value < onBelow;
        }
        if (!seeded) {
            seeded = true;
            state = want;
            sinceSec = nowSec;
            return;
        }
        if (want == state) {
            pendingSinceSec = Double.NaN;
            return;
        }
        if (Double.isNaN(pendingSinceSec)) {
            pendingSinceSec = nowSec;
        }
        if (nowSec - pendingSinceSec >= debounceSec) {
            state = want;
            sinceSec = nowSec;
            pendingSinceSec = Double.NaN;
            rose = state;
            fell = !state;
        }
    }

    /** Feeds a digital reading (true = present). */
    public void updateDigital(boolean present, double nowSec) {
        update(present ? Double.NEGATIVE_INFINITY : Double.POSITIVE_INFINITY, nowSec);
    }

    public boolean on() {
        return state;
    }

    public boolean rose() {
        return rose;
    }

    public boolean fell() {
        return fell;
    }

    /** Seconds in the current state. */
    public double heldFor(double nowSec) {
        return nowSec - sinceSec;
    }
}
