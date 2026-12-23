package org.firstinspires.ftc.fieldlab;

import java.util.Locale;

/**
 * FL-09 part d's back-and-forth turn, {@link #SWEEP_DEG} each side to stay in the camera view [est]. A non-finite IMU
 * reading or power gives NaN and the card must halt.
 */
public final class TurnSweep {
    /** Each side of the start heading, deg [est]. */
    public static final double SWEEP_DEG = 15.0;
    /** A part-d frame farther than this from the start heading is not counted as a miss (written to the header) [est]. */
    public static final double IN_VIEW_DEG = 20.0;
    /** The probe must turn at least this fast, or the card stops [est]. */
    public static final double PROBE_MIN_DPS = 5.0;
    /** Proportional gain on the rate error (fraction of the feed-forward) [est]. */
    public static final double RATE_KP = 0.5;
    /** The measured rate must stay over this while the power is high, or the guard's stall stop trips (deg/s) [est]. */
    public static final double STALL_MIN_DPS = 5.0;

    private double dir = 1.0;
    private double best;

    /** The probe's problem, or null when its turn rate (deg/s) gives a usable gain. */
    public static String probeProblem(double dps, double probePower) {
        if (Double.isNaN(dps) || Double.isInfinite(dps)) {
            return "the hub IMU gave no heading during the probe";
        }
        if (Math.abs(dps) < PROBE_MIN_DPS) {
            return String.format(Locale.US, "the robot did not turn at %.2f power (%.1f deg/s)", probePower, dps);
        }
        return null;
    }

    /** Starts a new rate step: the direction is kept, the best rate forgotten. */
    public void newRate() {
        best = 0.0;
    }

    /** Power before the clamp; {@code offDeg} from start, {@code gain} deg/s per unit power. NaN: halt. */
    public double power(double offDeg, double rateDps, double nominalDps, double gain) {
        if (!finite(offDeg) || !finite(rateDps) || !finite(gain) || gain == 0.0) {
            return Double.NaN;
        }
        if (offDeg > SWEEP_DEG) {
            dir = -1.0;
        } else if (offDeg < -SWEEP_DEG) {
            dir = 1.0;
        }
        best = Math.max(best, Math.abs(rateDps));
        double target = dir * nominalDps;
        return (target + RATE_KP * (target - rateDps)) / gain;
    }

    /** The sweep's direction (+1 or -1). */
    public double direction() {
        return dir;
    }

    /** The fastest |rate| this step, deg/s. */
    public double bestDps() {
        return best;
    }

    /** True when the step reached its nominal rate within the analyzer's band (the screen's warning). */
    public boolean reached(double nominalDps, double band) {
        return best >= (1.0 - band) * nominalDps;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
