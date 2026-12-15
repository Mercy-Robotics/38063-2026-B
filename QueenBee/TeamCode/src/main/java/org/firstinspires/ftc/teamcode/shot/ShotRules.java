package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.RuleGuards;
import org.firstinspires.ftc.teamcode.game.TagMap;

/**
 * The shot's rule locks (SHOT-PHYSICS.md 7.5 and 12.4; M4-PLAN.md G5); the match-rule margins are read from
 * {@link RuleGuards} (M5-PLAN.md G6). Each
 * answer is a {@code RULE_LOCK} sub-reason ({@link FireReasons}), {@code SUB_NONE} when the shot is allowed:
 * <ul>
 *   <li><b>G417</b>: never a shot at the opponent's CELL ({@code SUB_G417}).</li>
 *   <li><b>The lob's piece</b> (7.5): a FLOWER target only with our own NECTAR at the head; POLLEN, an opponent NECTAR,
 *       or an untyped ball is refused ({@code SUB_LOB_PIECE}).</li>
 *   <li><b>G410</b>: no NECTAR in a FLOWER before 1:00 of TeleOp is left. The FLOWERs count as unlocked only in a
 *       running TeleOp with at most {@code 60 s - FLOWER_UNLOCK_MARGIN_S} left (the margin covers the robot clock's lag
 *       [VERIFY]). Before it, the lob is refused ({@code SUB_G410_LOB}) and a NECTAR arc near a FLOWER axis too
 *       ({@code SUB_FLOWER_PATH_CONFLICT}, {@link FlowerTarget#pathConflict}).</li>
 *   <li><b>G403</b>: no gate turn in the transition: in AUTO, none in the last {@link #AUTO_LAST_GATE_S} (AUTO-PLANNER.md
 *       12.2: no new gate turn after 29.4 s), or once AUTO has stopped ({@code SUB_G403}).</li>
 *   <li><b>G404</b>: everything at rest by 0:00: in TeleOp, none in the last {@link #END_STOP_MARGIN_S}, or once TeleOp
 *       has stopped ({@code SUB_G404}).</li>
 * </ul>
 * The rules apply in AUTO and TeleOp only (pit and tuning OpModes have no match clock). Pure Java; allocation-free.
 */
public final class ShotRules {
    /** {@code MatchInputs.Kind} and {@code Phase} ordinals as {@link ShotInputs} carries them. */
    static final int KIND_AUTO = 0;
    static final int KIND_TELEOP = 1;
    static final int PHASE_RUNNING = 1;
    static final int PHASE_STOPPED = 2;
    /** G410: the FLOWERs unlock with 1:00 of TeleOp left (Competition Manual TU13 G410). */
    public static final double FLOWER_UNLOCK_LEFT_S = RuleGuards.FLOWER_UNLOCK_LEFT_S;
    /*
     * The G403 and G404 margins count time left from the robot's own START (ShotStep). If START lags the field clock,
     * time left reads high by the lag and these margins fire late, the unsafe side [VERIFY: measure the START lag on the
     * field and size the margins to cover it].
     */
    /** G403: AUTO's last gate turn starts by 29.4 s of 30; the margin lives in {@link RuleGuards} (M5-PLAN.md G6). */
    public static final double AUTO_LAST_GATE_S = RuleGuards.AUTO_LAST_GATE_S;
    /** G404: TeleOp's end stop margin, everything still by 0:00; the margin lives in {@link RuleGuards}. */
    public static final double END_STOP_MARGIN_S = RuleGuards.END_STOP_MARGIN_S;

    private final ShotParams p;

    public ShotRules(ShotParams params) {
        this.p = params;
    }

    /** True once the FLOWERs are unlocked for NECTAR (G410). */
    public boolean flowerUnlocked(ShotInputs in) {
        return in.opModeKindCode == KIND_TELEOP && in.matchPhaseCode == PHASE_RUNNING
                && in.timeLeftS <= FLOWER_UNLOCK_LEFT_S - p.flowerUnlockMarginS;
    }

    /**
     * The {@code RULE_LOCK} sub-reason for a shot at {@code t} by {@code own} with {@code piece}, the arc's first
     * {@code points} points given ({@code arcXyz} may be null before the check has run: then the path conflict is not
     * checked).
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
            return FireReasons.SUB_LOB_PIECE; // 7.5: only our own NECTAR at the FIFO head is lobbed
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

    /**
     * True when a CELL target id is on our own HIVE (G417). The check is the HIVE only: which of its two CELLs is up is
     * {@code HiveModel}'s answer, and {@code HiveModel.target} only ever hands out our up CELL.
     */
    public static boolean ownCell(Alliance own, int cellTargetId) {
        if (own == null || cellTargetId < 0) {
            return false;
        }
        int hive = cellTargetId / 2;
        int ownHive = own == Alliance.RED ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        return hive == ownHive;
    }
}
