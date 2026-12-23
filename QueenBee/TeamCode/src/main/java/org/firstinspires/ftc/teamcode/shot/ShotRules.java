package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.game.TagMap;

/**
 * The shot's rule locks. {@link #check} returns a {@code FireReasons} RULE_LOCK sub-reason. The clocks count from the
 * robot's own START; the margins are {@link RuleGuards}'s.
 */
public final class ShotRules {
    /** {@code MatchInputs.Kind} and {@code Phase} ordinals. */
    static final int KIND_AUTO = 0;
    static final int KIND_TELEOP = 1;
    static final int PHASE_RUNNING = 1;
    static final int PHASE_STOPPED = 2;
    /** G410. */
    public static final double FLOWER_UNLOCK_LEFT_S = RuleGuards.FLOWER_UNLOCK_LEFT_S;
    /** G403. */
    public static final double AUTO_LAST_GATE_S = RuleGuards.AUTO_LAST_GATE_S;
    /** G404. */
    public static final double END_STOP_MARGIN_S = RuleGuards.END_STOP_MARGIN_S;

    private final ShotParams p;

    public ShotRules(ShotParams params) {
        this.p = params;
    }

    public boolean flowerUnlocked(ShotInputs in) {
        return in.opModeKindCode == KIND_TELEOP && in.matchPhaseCode == PHASE_RUNNING
                && in.timeLeftS <= FLOWER_UNLOCK_LEFT_S - p.flowerUnlockMarginS;
    }

    /**
     * The RULE_LOCK sub-reason for this shot, or SUB_NONE. {@code arcXyz} holds {@code points} (x, y, z) triples, or is
     * null.
     */
    public int check(ShotInputs in, Alliance own, ShotTarget t, BallType piece, float[] arcXyz, int points) {
        if (t != null && t.kind == ShotTarget.KIND_HIVE_CELL && !ownCell(own, t.id)) {
            return FireReasons.SUB_G417;
        }
        boolean auto = in.opModeKindCode == KIND_AUTO;
        boolean tele = in.opModeKindCode == KIND_TELEOP;
        if (auto && (in.matchPhaseCode == PHASE_STOPPED
                || (in.matchPhaseCode == PHASE_RUNNING && in.timeLeftS <= AUTO_LAST_GATE_S))) {
            return FireReasons.SUB_G403;
        }
        if (tele && (in.matchPhaseCode == PHASE_STOPPED
                || (in.matchPhaseCode == PHASE_RUNNING && in.timeLeftS <= END_STOP_MARGIN_S))) {
            return FireReasons.SUB_G404;
        }
        if (t != null && t.kind == ShotTarget.KIND_FLOWER_TOP && piece != BallType.OWN_NECTAR) {
            return FireReasons.SUB_LOB_PIECE;
        }
        boolean unlocked = flowerUnlocked(in);
        if (t != null && t.kind == ShotTarget.KIND_FLOWER_TOP && !unlocked) {
            return FireReasons.SUB_G410_LOB;
        }
        if (arcXyz != null && t != null && t.kind == ShotTarget.KIND_HIVE_CELL
                && FlowerTarget.pathConflict(arcXyz, points, piece, unlocked, p)) {
            return FireReasons.SUB_FLOWER_PATH_CONFLICT;
        }
        return FireReasons.SUB_NONE;
    }

    /** G417, by HIVE only: which of its CELLs is up is {@code HiveModel}'s job. */
    public static boolean ownCell(Alliance own, int cellTargetId) {
        if (own == null || cellTargetId < 0) {
            return false;
        }
        int hive = cellTargetId / 2;
        int ownHive = own == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        return hive == ownHive;
    }
}
