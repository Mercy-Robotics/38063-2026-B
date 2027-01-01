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
    /** Blocked this long after a gate turn means "stuck blocked" (s). */
    public double stuckBlockedS = 3.0;

    private double passAtS = Double.NaN;
    private int misses;
    private int dips;
    /** The start of the first gate turn that found S2 blocked, while it has stayed blocked; NaN when none. */
    private double turnBlockedSinceS = Double.NaN;
    private boolean turning;
    private boolean faulted;
    private boolean raisedThisLoop;
    private Why why = Why.NONE;

    /**
     * One loop.
     * @param s1Pass a ball entered at S1 this loop
     * @param gateTurned the gate crank turned this loop
     * @param dipWithoutEdge the wheel dipped for a shot that S2 never saw
     */
    public void update(double tS, boolean s1Pass, boolean s2Rising, boolean s2Blocked, boolean indexerForward,
                       boolean gateTurned, boolean dipWithoutEdge) {
        raisedThisLoop = false;
        if (faulted) {
            return;
        }
        if (s2Rising) {
            dips = 0;
        }
        if (dipWithoutEdge && ++dips >= dipFaultCount) {
            raise(Why.DIP_WITHOUT_EDGE);
            return;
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
        // the next ball that slides up during a turn and waits there is not a stuck beam
        boolean turnStarts = gateTurned && !turning;
        turning = gateTurned;
        if (s2Blocked) {
            if (turnStarts && Double.isNaN(turnBlockedSinceS)) {
                turnBlockedSinceS = tS;
            }
            if (!Double.isNaN(turnBlockedSinceS) && tS - turnBlockedSinceS >= stuckBlockedS - 1e-9) {
                raise(Why.STUCK_BLOCKED);
            }
        } else {
            turnBlockedSinceS = Double.NaN;
        }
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
        turnBlockedSinceS = Double.NaN;
        turning = false;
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
