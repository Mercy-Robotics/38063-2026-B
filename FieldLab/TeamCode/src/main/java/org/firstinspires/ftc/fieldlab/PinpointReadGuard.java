package org.firstinspires.ftc.fieldlab;

import java.util.Locale;

/**
 * Rejects bad Pinpoint reads (AUTO-SPIN lessons, M2-PLAN.md G18; AUTO-SPIN patch 03's PoseGuard): a read whose device
 * status is not READY, a NaN or infinite x, y, or heading, and a read of exactly (0, 0, 0) (what a failed I2C read
 * returns when CRC is off). Each rejection is counted by reason, so FL-16 and the screens can show them. A read rejected
 * only for (0, 0, 0) still carries usable pod counts ({@link #countsUsable(Reject)}): a freshly zeroed, still Pinpoint
 * reads exactly that, so the still check keeps counting through it. Pure logic.
 */
public final class PinpointReadGuard {
    /** Why a read was rejected. */
    public enum Reject {
        NONE, NOT_READY, NAN, INFINITE, ZERO
    }

    private long accepted;
    private long nan;
    private long infinite;
    private long zero;
    private long notReady;
    private Reject last = Reject.NONE;

    /** True when the read is usable; false (and counted) when rejected. The status is taken as READY. */
    public boolean accept(double xMm, double yMm, double headingRad) {
        return accept(xMm, yMm, headingRad, true);
    }

    /** True when the read is usable; false (and counted) when rejected. {@code ready}: the device status is READY. */
    public boolean accept(double xMm, double yMm, double headingRad, boolean ready) {
        last = ready ? check(xMm, yMm, headingRad) : Reject.NOT_READY;
        switch (last) {
            case NOT_READY:
                notReady++;
                return false;
            case NAN:
                nan++;
                return false;
            case INFINITE:
                infinite++;
                return false;
            case ZERO:
                zero++;
                return false;
            default:
                accepted++;
                return true;
        }
    }

    /** The rejection reason of one read, without counting it. */
    public static Reject check(double xMm, double yMm, double headingRad) {
        if (Double.isNaN(xMm) || Double.isNaN(yMm) || Double.isNaN(headingRad)) {
            return Reject.NAN;
        }
        if (Double.isInfinite(xMm) || Double.isInfinite(yMm) || Double.isInfinite(headingRad)) {
            return Reject.INFINITE;
        }
        if (xMm == 0.0 && yMm == 0.0 && headingRad == 0.0) {
            return Reject.ZERO;
        }
        return Reject.NONE;
    }

    /**
     * True when a read with this result still has trustworthy pod counts for {@link StillCheck}: accepted, or rejected
     * only for reading exactly (0, 0, 0) (the status was READY and every value finite).
     */
    public static boolean countsUsable(Reject r) {
        return r == Reject.NONE || r == Reject.ZERO;
    }

    public Reject last() {
        return last;
    }

    public long accepted() {
        return accepted;
    }

    public long nanCount() {
        return nan;
    }

    public long infiniteCount() {
        return infinite;
    }

    public long zeroCount() {
        return zero;
    }

    public long notReadyCount() {
        return notReady;
    }

    public long rejected() {
        return notReady + nan + infinite + zero;
    }

    /** The screen line. */
    public String statusLine() {
        return String.format(Locale.US, "Pinpoint reads: %d ok, %d rejected (not READY %d, NaN %d, infinite %d, exactly"
                + " 0,0,0 %d)", accepted, rejected(), notReady, nan, infinite, zero);
    }
}
