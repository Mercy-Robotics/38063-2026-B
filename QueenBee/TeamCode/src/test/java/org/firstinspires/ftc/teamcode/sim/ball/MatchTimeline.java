package org.firstinspires.ftc.teamcode.sim.ball;

/**
 * The match clock the referee and the human player read (manual 10.4: AUTO 30 s, transition 8 s, TELEOP 2:00; the
 * FLOWER and all-NECTAR cue at 1:00; ENDGAME the final 0:20). A scenario sets the times on the sim clock (ns); unset
 * times are {@link #UNSET}. TeleOp-only runs mark the TeleOp INIT as the transition, since nothing may move then
 * (G403).
 */
public final class MatchTimeline {
    public static final long UNSET = Long.MIN_VALUE;
    /** TELEOP length, s (manual 10.4). */
    public static final double TELEOP_S = 120.0;
    /** The 1:00 cue: FLOWER scoring opens and all remaining NECTAR may be entered (manual 10.1, G426); not a phase. */
    public static final double FLOWER_OPENS_LEFT_S = 60.0;
    /** ENDGAME: the final 0:20 of TELEOP (BIOBUZZ, manual Table 9-1). */
    public static final double ENDGAME_LEFT_S = 20.0;

    /** Start of the transition (or the TeleOp INIT), ns. */
    public long transitionNs = UNSET;
    /** TELEOP start (START pressed), ns. */
    public long teleopNs = UNSET;

    public void transition(long atNs) {
        transitionNs = atNs;
    }

    public void teleop(long atNs) {
        teleopNs = atNs;
    }

    /** 0:00, ns ({@link #UNSET} before TELEOP starts). */
    public long endNs() {
        return teleopNs == UNSET ? UNSET : teleopNs + (long) (TELEOP_S * 1e9);
    }

    /** In the transition (or the TeleOp INIT) at {@code tNs}. */
    public boolean inTransition(long tNs) {
        return transitionNs != UNSET && tNs >= transitionNs && (teleopNs == UNSET || tNs < teleopNs);
    }

    /** TELEOP running at {@code tNs} (before 0:00). */
    public boolean inTeleop(long tNs) {
        return teleopNs != UNSET && tNs >= teleopNs && tNs < endNs();
    }

    /** At or after 0:00. */
    public boolean ended(long tNs) {
        return teleopNs != UNSET && tNs >= endNs();
    }

    /** Seconds left in TELEOP (120 before START, 0 after the end). */
    public double leftS(long tNs) {
        if (teleopNs == UNSET || tNs < teleopNs) {
            return TELEOP_S;
        }
        return Math.max(0.0, TELEOP_S - (tNs - teleopNs) * 1e-9);
    }
}
