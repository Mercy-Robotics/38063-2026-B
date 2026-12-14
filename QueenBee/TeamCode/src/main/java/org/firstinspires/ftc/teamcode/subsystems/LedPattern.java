package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.QbTuning.Led;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The one driver LED (proposal/controls.json "feedback"; R202 and R613: 5 Hz or slower, never pure red or blue).
 * Priority: purple = jam; orange flash = opponent NECTAR rejected (1 s); amber = suspect count, or the turret or lift not homed
 * (homing, unhomed, or faulted); green = ready to fire;
 * white blinks = the count (0 to 4 blinks, then a pause). Returns the indicator's servo position. Pure Java.
 */
@PortedFrom("skeleton:logic/control/LedPattern.java")
public final class LedPattern {
    private LedPattern() {
    }

    public static double position(boolean jam, double sinceRejectSec, boolean suspect, boolean readyToFire, int count,
                                  double nowSec) {
        if (jam) {
            return Led.PURPLE;
        }
        if (sinceRejectSec < 1.0) {
            return blink(nowSec, 0.25) ? Led.ORANGE : Led.OFF;
        }
        if (suspect) {
            return Led.AMBER;
        }
        if (readyToFire) {
            return Led.GREEN;
        }
        return countBlink(count, nowSec) ? Led.WHITE : Led.OFF;
    }

    /** On for the first half of each period; the half period is never under 0.1 s (5 Hz). */
    static boolean blink(double nowSec, double halfPeriodSec) {
        double h = Math.max(Led.MIN_HALF_PERIOD_SEC, halfPeriodSec);
        return ((long) Math.floor(nowSec / h)) % 2 == 0;
    }

    /** {@code count} blinks of 0.2 s on and 0.2 s off, then a 1 s pause. Count 0: off. */
    public static boolean countBlink(int count, double nowSec) {
        if (count <= 0) {
            return false;
        }
        double cycle = count * 0.4 + 1.0;
        double t = nowSec % cycle;
        if (t >= count * 0.4) {
            return false;
        }
        return (t % 0.4) < 0.2;
    }
}
