package org.firstinspires.ftc.fieldlab;

/**
 * Re-zero the Pinpoint only when the robot has been still (AUTO-SPIN lesson, M2-PLAN.md G18; README L2 amended): still
 * means both pod counts stayed within {@link #STILL_TICKS} of where they were for {@link #STILL_S} (1 s). Any change
 * beyond that, or an invalid read, restarts the second. Pure logic: time and counts are passed in.
 * <p>
 * FL-16 step 6 is the one deliberate zero while moving; it bypasses this check on purpose and says so on its screen.
 */
public final class StillCheck {
    /** The still time before a zero (README L2 amended). */
    public static final double STILL_S = 1.0;
    /** Pod counts may move this many ticks and still count as still (encoder edge dither) [est]. */
    public static final int STILL_TICKS = 2;

    private final long stillNs;
    private final int ticks;
    private boolean have;
    private int anchorX;
    private int anchorY;
    private long sinceNs;
    private long lastNs;

    public StillCheck() {
        this(STILL_S, STILL_TICKS);
    }

    public StillCheck(double stillS, int stillTicks) {
        this.stillNs = (long) (stillS * 1e9);
        this.ticks = Math.max(0, stillTicks);
    }

    /** One sample of the pod counts. valid = false (a rejected Pinpoint read) restarts the still time. */
    public void update(long nowNs, int encoderX, int encoderY, boolean valid) {
        lastNs = nowNs;
        if (!valid) {
            have = false;
            return;
        }
        if (!have || Math.abs(encoderX - anchorX) > ticks || Math.abs(encoderY - anchorY) > ticks) {
            have = true;
            anchorX = encoderX;
            anchorY = encoderY;
            sinceNs = nowNs;
        }
    }

    /** True once the counts have been still for the full second: a Pinpoint zero is allowed now. */
    public boolean still() {
        return have && lastNs - sinceNs >= stillNs;
    }

    /** Seconds the robot has been still so far (0 when moving or unknown). */
    public double stillSeconds() {
        return have ? (lastNs - sinceNs) / 1e9 : 0.0;
    }

    /** Forgets the history (after a zero, the counts jump to 0: wait a new second). */
    public void reset() {
        have = false;
    }

    /** The screen line. */
    public String statusLine() {
        return still() ? "Still: yes (a Pinpoint zero is allowed)"
                : String.format(java.util.Locale.US, "Still: no (%.1f of %.1f s)", stillSeconds(), stillNs / 1e9);
    }
}
