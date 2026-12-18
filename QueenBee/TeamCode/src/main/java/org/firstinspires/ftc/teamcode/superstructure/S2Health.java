package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The S2 break-beam's health (ARCHITECTURE.md 7.2 "S2 break-beam fault"; M5-PLAN.md G5: pure, in the superstructure, so
 * it runs in the sim and in replay on logged inputs only):
 * <ul>
 *   <li><b>stuck clear</b>: an S1 pass while the gate was empty, followed by no S2 rising edge within
 *       {@link #passToEdgeS} (1.5 s) while the indexer runs, {@link #stuckClearCount} (2) times in a row; or a shot's
 *       wheel dip with no S2 edge;</li>
 *   <li><b>stuck blocked</b>: S2 blocked for over {@link #stuckBlockedS} (3 s [est, TUNE]) while the gate turned at least
 *       once, timed from the first gate turn of the blocked spell (a staged ball may wait any time for its shot; the
 *       turn should take it off the beam).</li>
 * </ul>
 * Either raises {@code S2_FAULT}, latched until the next INIT ({@link #resetForInit}): the count falls back to S1 passes
 * and wheel dips with the cap {@link #FAULT_CAP} (the intake stops at 3 held, not 4, G407), and FLOWER pulls are refused
 * (they need a known-empty robot). Every wait has its timeout above. Pure, SI, allocation-free.
 */
public final class S2Health {
    /** The held cap while S2 is faulted (G407 with margin). */
    public static final int FAULT_CAP = 3;

    /** Why S2 faulted. */
    public enum Why { NONE, STUCK_CLEAR, STUCK_BLOCKED, DIP_WITHOUT_EDGE }

    /** S1 pass to S2 edge (s) [est, TUNE]. */
    public double passToEdgeS = 1.5;
    /** Misses in a row that make "stuck clear". */
    public int stuckClearCount = 2;
    /** Blocked this long with a gate turn is "stuck blocked" (s) [est, TUNE]. */
    public double stuckBlockedS = 3.0;

    private int[] slots;
    private double passAtS = Double.NaN;
    private int misses;
    /** The first gate turn of this blocked spell (s), NaN when S2 is clear or the gate has not turned in it. */
    private double turnBlockedSinceS = Double.NaN;
    private boolean faulted;
    private boolean raisedThisLoop;
    private Why why = Why.NONE;

    /** The bound tunables ({@code QbTuning.Index}). */
    private static final String[] NAMES = {"Index.S2_CLEAR_FAULT_S", "Index.S2_CLEAR_FAULT_COUNT", "Index.S2_BLOCKED_FAULT_S"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        passToEdgeS = Superstructure.read(v, slots[0], passToEdgeS);
        stuckClearCount = Superstructure.readInt(v, slots[1], stuckClearCount);
        stuckBlockedS = Superstructure.read(v, slots[2], stuckBlockedS);
    }

    /**
     * One loop.
     *
     * @param s1Pass          an S1 pass started this loop (a ball entered)
     * @param s2Rising        S2 went blocked this loop
     * @param s2Blocked       S2 is blocked now
     * @param indexerForward  the indexer runs forward
     * @param gateTurned      the gate crank turned (or finished a turn) this loop
     * @param dipWithoutEdge  a shot's wheel dip came with no S2 edge (from {@code FireMachine})
     */
    public void update(double tS, boolean s1Pass, boolean s2Rising, boolean s2Blocked, boolean indexerForward,
                       boolean gateTurned, boolean dipWithoutEdge) {
        raisedThisLoop = false;
        if (faulted) {
            return;
        }
        if (dipWithoutEdge) {
            raise(Why.DIP_WITHOUT_EDGE);
            return;
        }
        // stuck clear
        if (s2Rising) {
            passAtS = Double.NaN;
            misses = 0;
        } else if (!Double.isNaN(passAtS)) {
            if (!indexerForward) {
                passAtS = Double.NaN; // the wait only runs while the indexer runs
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
        // stuck blocked
        if (s2Blocked) {
            if (gateTurned && Double.isNaN(turnBlockedSinceS)) {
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

    /** A new INIT (or Robot Check's S2 step passed). */
    public void resetForInit() {
        faulted = false;
        raisedThisLoop = false;
        why = Why.NONE;
        passAtS = Double.NaN;
        misses = 0;
        turnBlockedSinceS = Double.NaN;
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

    /** The G407 cap now: 4, or 3 with S2 faulted. */
    public int cap(int normalCap) {
        return faulted ? Math.min(normalCap, FAULT_CAP) : normalCap;
    }
}
