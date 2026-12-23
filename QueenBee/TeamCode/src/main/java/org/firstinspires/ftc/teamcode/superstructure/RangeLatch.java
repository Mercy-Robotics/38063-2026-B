package org.firstinspires.ftc.teamcode.superstructure;

/**
 * Latches when a measured position passes its hard stop plus a margin. The mechanism then gets no power until a re-home
 * or the next INIT confirm clears it; the reading coming back does not.
 */
public final class RangeLatch {
    private boolean latched;
    private boolean raisedThisLoop;

    /**
     * One loop; returns true while latched. A non-finite reading is missing and changes nothing. {@code evaluate} is
     * false while the position is unknown.
     */
    public boolean update(double measured, double low, double high, boolean evaluate) {
        raisedThisLoop = false;
        if (latched || !evaluate || Double.isNaN(measured) || Double.isInfinite(measured)) {
            return latched;
        }
        if (measured < low || measured > high) {
            latched = true;
            raisedThisLoop = true;
        }
        return latched;
    }

    public void clear() {
        latched = false;
    }

    public boolean latched() {
        return latched;
    }

    /** True on the loop the latch was raised. */
    public boolean raisedThisLoop() {
        return raisedThisLoop;
    }
}
