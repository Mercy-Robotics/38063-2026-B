package org.firstinspires.ftc.teamcode.superstructure;

/**
 * {@code FAULT_RANGE} for one mechanism (ARCHITECTURE.md 7.2, championship A2, 971's range latch): a measured position
 * beyond its hard stop plus a margin latches the fault. The mechanism's output is 0 the same loop and its goals are
 * refused. The latch clears <b>only</b> by a re-home after START ({@link #clearByRehome}) or at the next INIT confirm
 * ({@link #clearByInitConfirm}), never by the reading coming back. A non-finite reading is missing, never a position
 * (G24): it neither latches nor clears. The limits come from the caller each loop (lift -5 mm and 155 mm, turret
 * +/-203 deg, the hood and shovel feedback stop bands [TUNE, from {@code QbConfig}]). Pure, SI, allocation-free.
 */
public final class RangeLatch {
    private final String name;
    private boolean latched;
    private boolean raisedThisLoop;
    private double latchedAt = Double.NaN;

    public RangeLatch(String name) {
        this.name = name;
    }

    /**
     * One loop. Returns true while latched.
     *
     * @param measured the measured position in the mechanism's unit (NaN = missing: no change)
     * @param low      the lowest legal reading (the low hard stop minus the margin)
     * @param high     the highest legal reading
     * @param evaluate false while the position is unknown (a turret with no valid zero): no check
     */
    public boolean update(double measured, double low, double high, boolean evaluate) {
        raisedThisLoop = false;
        if (latched || !evaluate || Double.isNaN(measured) || Double.isInfinite(measured)) {
            return latched;
        }
        if (measured < low || measured > high) {
            latched = true;
            raisedThisLoop = true;
            latchedAt = measured;
        }
        return latched;
    }

    /** A successful re-home after START cleared it. */
    public void clearByRehome() {
        latched = false;
        latchedAt = Double.NaN;
    }

    /** The next INIT confirm cleared it. */
    public void clearByInitConfirm() {
        latched = false;
        latchedAt = Double.NaN;
    }

    public boolean latched() {
        return latched;
    }

    /** True on the loop the latch was raised (one alert per episode). */
    public boolean raisedThisLoop() {
        return raisedThisLoop;
    }

    /** The reading that latched it (NaN when clear). */
    public double latchedAt() {
        return latchedAt;
    }

    public String name() {
        return name;
    }
}
