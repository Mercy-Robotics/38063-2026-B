package org.firstinspires.ftc.teamcode.superstructure;

/**
 * Watches the S2 break-beam. A fault latches until the next INIT; the count then falls back to S1 passes and wheel dips
 * with a lower cap, and FLOWER pulls are refused.
 */
public final class S2Health {
    /** The held cap while S2 is faulted (G407 with margin). */
    public static final int FAULT_CAP = 3;

    public enum Why { NONE, STUCK_CLEAR, STUCK_BLOCKED, DIP_WITHOUT_EDGE }

    /** An S1 pass must reach S2 within this (s, indexer running). */
    public double passToEdgeS = 1.5;
    /** Misses in a row that mean "stuck clear". */
    public int stuckClearCount = 2;
    /**
     * Shots by the wheel dip alone, with no S2 edge between them, that mean "stuck clear". One happens on a healthy beam:
     * a ball rests with a hole on it, at most 9 of 100 times. Four in a row is under 1 match in 100 at 50 shots.
     */
    public int dipFaultCount = 4;
    /** Blocked this long after the gate crank gave up (GATE_FAULT) means "stuck blocked" (s). */
    public double stuckBlockedS = 3.0;

    private double passAtS = Double.NaN;
    private int misses;
    private int dips;
    private double blockedSinceS = Double.NaN;
    private boolean faulted;
    private boolean raisedThisLoop;
    private Why why = Why.NONE;

    /**
     * One loop.
     * @param s1Pass a ball entered at S1 this loop
     * @param gateGaveUp the gate crank is in its fault: the turn and the retry never saw the beam clear
     */
    public void update(double tS, boolean s1Pass, boolean s2Rising, boolean s2Blocked, boolean indexerForward,
                       boolean gateGaveUp) {
        raisedThisLoop = false;
        if (faulted) {
            return;
        }
        if (s2Rising) {
            dips = 0;
        }
        if (s2Rising) {
            passAtS = Double.NaN;
            misses = 0;
        } else if (!Double.isNaN(passAtS)) {
            if (!indexerForward) {
                passAtS = Double.NaN;
            } else if (tS - passAtS >= passToEdgeS - 1e-9) {
                passAtS = Double.NaN;
                misses++;
                if (misses >= stuckClearCount) {
                    raise(Why.STUCK_CLEAR);
                    return;
                }
            }
        }
        if (s1Pass && !s2Blocked && Double.isNaN(passAtS)) {
            passAtS = tS;
        }
        // Only the crank's own giving up blames the beam: a ball stays on S2 fairly after a halted turn, and one that
        // slid up touching the ball ahead leaves a gap too short (4 to 24 ms) for a loop to see
        if (s2Blocked && gateGaveUp) {
            if (Double.isNaN(blockedSinceS)) {
                blockedSinceS = tS;
            }
            if (tS - blockedSinceS >= stuckBlockedS - 1e-9) {
                raise(Why.STUCK_BLOCKED);
            }
        } else {
            blockedSinceS = Double.NaN;
        }
    }

    /** The wheel dipped for a shot that S2 never saw. */
    public void dipWithoutEdge() {
        if (!faulted && ++dips >= dipFaultCount) {
            raise(Why.DIP_WITHOUT_EDGE);
        }
    }

    /** S2 has not moved since a shot by the dip alone: two touching balls, or a dead beam. */
    public boolean doubt(boolean s2Blocked) {
        return dips > 0 && s2Blocked;
    }

    /** The gate found the lane empty with S2 still blocked. */
    public void stuckBlocked() {
        if (!faulted) {
            raise(Why.STUCK_BLOCKED);
        }
    }

    /** A loop without a beam reading: it proves nothing, so the waits start over. */
    public void unread() {
        raisedThisLoop = false;
        passAtS = Double.NaN;
        blockedSinceS = Double.NaN;
    }

    private void raise(Why w) {
        faulted = true;
        raisedThisLoop = true;
        why = w;
    }

    public void resetForInit() {
        faulted = false;
        raisedThisLoop = false;
        why = Why.NONE;
        passAtS = Double.NaN;
        misses = 0;
        dips = 0;
        blockedSinceS = Double.NaN;
    }

    public boolean faulted() {
        return faulted;
    }

    public boolean raisedThisLoop() {
        return raisedThisLoop;
    }

    public Why why() {
        return why;
    }

    /** The G407 cap now. */
    public int cap(int normalCap) {
        return faulted ? Math.min(normalCap, FAULT_CAP) : normalCap;
    }
}
