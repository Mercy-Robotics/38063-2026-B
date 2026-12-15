package org.firstinspires.ftc.fieldlab;

import java.util.Locale;

/**
 * Cross-checks the Pinpoint heading against the hub IMU (AUTO-SPIN lesson, M2-PLAN.md G18; README R-SPIN-1: hold).
 * Each sensor's heading change since {@link #reference(double, double)} is compared; when they disagree by more than
 * {@link #LIMIT_DEG} (10 deg [est]) the check trips and stays tripped until {@link #reset()}, and the card stops every
 * motor at zero power ({@link FieldLabGuard#stop(String)}). While the robot moves, losing either heading counts as a
 * disagreement ({@link #updateWhileMoving}): a check that cannot run is not a pass. Pure logic: headings are passed in,
 * in radians.
 * <p>
 * Deviation from AUTO-SPIN patch 04 (recorded in docs/m2/M2-REPORT.md "Review fixes"; M3 must not copy this class): it
 * trips on one loop over the limit, not after 3 loops, and has no rule that turns the check off on an IMU fault (an IMU
 * that jumps, reads exactly 0, or freezes). Both differences fail toward a stop, which suits a test card.
 */
public final class HeadingCheck {
    /** The disagreement that stops the card [est]. */
    public static final double LIMIT_DEG = 10.0;

    private final double limitRad;
    private boolean referenced;
    private double pinpoint0;
    private double imu0;
    private double disagreementRad;
    private double worstRad;
    private boolean tripped;
    private long checks;
    private String unreadable;

    public HeadingCheck() {
        this(LIMIT_DEG);
    }

    public HeadingCheck(double limitDeg) {
        this.limitRad = Math.toRadians(limitDeg);
    }

    /** Takes both headings as the common zero (call when still, before the moving part). Ignored once tripped. */
    public void reference(double pinpointRad, double imuRad) {
        if (tripped || !finite(pinpointRad) || !finite(imuRad)) {
            return;
        }
        pinpoint0 = pinpointRad;
        imu0 = imuRad;
        referenced = true;
        disagreementRad = 0.0;
    }

    /**
     * One comparison. Returns true when the check is (or now becomes) tripped. Before a reference, or with a
     * non-finite heading (the read guards reject those), nothing is compared.
     */
    public boolean update(double pinpointRad, double imuRad) {
        if (tripped) {
            return true;
        }
        if (!referenced || !finite(pinpointRad) || !finite(imuRad)) {
            return false;
        }
        checks++;
        disagreementRad = wrap((pinpointRad - pinpoint0) - (imuRad - imu0));
        double a = Math.abs(disagreementRad);
        if (a > worstRad) {
            worstRad = a;
        }
        if (a > limitRad) {
            tripped = true;
        }
        return tripped;
    }

    /**
     * One comparison while the robot moves: as {@link #update}, but after the reference a non-finite heading from either
     * sensor trips the check (the cross-check would otherwise be off without a word).
     */
    public boolean updateWhileMoving(double pinpointRad, double imuRad) {
        if (tripped) {
            return true;
        }
        if (referenced && (!finite(pinpointRad) || !finite(imuRad))) {
            unreadable = !finite(imuRad) ? "hub IMU" : "Pinpoint";
            tripped = true;
            return true;
        }
        return update(pinpointRad, imuRad);
    }

    public boolean tripped() {
        return tripped;
    }

    public boolean referenced() {
        return referenced;
    }

    public double disagreementDeg() {
        return Math.toDegrees(disagreementRad);
    }

    public double worstDeg() {
        return Math.toDegrees(worstRad);
    }

    public long checks() {
        return checks;
    }

    /** Clears the trip and the reference (a new run). */
    public void reset() {
        tripped = false;
        referenced = false;
        disagreementRad = 0.0;
        worstRad = 0.0;
        unreadable = null;
    }

    /** The stop reason for the guard. */
    public String reason() {
        if (unreadable != null) {
            return unreadable + " heading unreadable while moving (the Pinpoint vs hub IMU check cannot run)";
        }
        return String.format(Locale.US, "heading disagreement %.1f deg (Pinpoint vs hub IMU, limit %.0f deg)",
                disagreementDeg(), Math.toDegrees(limitRad));
    }

    /** The screen line. */
    public String statusLine() {
        if (tripped) {
            return "Heading check: TRIPPED, " + reason();
        }
        if (!referenced) {
            return "Heading check: waiting for a still reference";
        }
        return String.format(Locale.US, "Heading check: ok (%.1f deg apart, worst %.1f)", disagreementDeg(), worstDeg());
    }

    /** An angle wrapped to [-pi, pi). */
    static double wrap(double a) {
        double r = (a + Math.PI) % (2.0 * Math.PI);
        if (r < 0.0) {
            r += 2.0 * Math.PI;
        }
        return r - Math.PI;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
