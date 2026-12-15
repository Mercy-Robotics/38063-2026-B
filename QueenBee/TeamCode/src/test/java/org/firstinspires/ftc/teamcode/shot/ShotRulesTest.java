package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

/**
 * ShotRules (SHOT-PHYSICS.md 12.4 RULE_LOCK; M4-PLAN.md 1.1): G417 (never the opponent's CELL), G403 (AUTO end), G404
 * (TeleOp end), G410 (FLOWERs locked until 1:00 left plus FLOWER_UNLOCK_MARGIN_S; the lob and the NECTAR path), and
 * the lob's piece (7.5: only our own NECTAR; M4 review).
 */
public class ShotRulesTest {
    private static ShotInputs tele(double left) {
        ShotInputs in = new ShotInputs();
        in.opModeKindCode = ShotRules.KIND_TELEOP;
        in.matchPhaseCode = ShotRules.PHASE_RUNNING;
        in.timeLeftS = left;
        return in;
    }

    private static ShotTarget cell(int hive) {
        HiveModel h = new HiveModel();
        h.assume(hive, true);
        ShotTarget t = new ShotTarget();
        h.target(hive == TagMap.HIVE_RED ? Alliance.RED : Alliance.BLUE, 0L, t);
        return t;
    }

    @Test
    public void g417NeverTheOpponentCell() {
        ShotRules r = new ShotRules(ShotFixtures.freshParams());
        ShotTarget blue = cell(TagMap.HIVE_BLUE);
        assertEquals(FireReasons.SUB_G417, r.check(tele(90), Alliance.RED, blue, BallType.POLLEN, null, 0));
        assertEquals(FireReasons.SUB_NONE, r.check(tele(90), Alliance.BLUE, blue, BallType.POLLEN, null, 0));
        assertEquals(FireReasons.SUB_G417, r.check(tele(90), null, blue, BallType.POLLEN, null, 0));
        assertTrue(ShotRules.ownCell(Alliance.RED, HiveModel.cellTargetId(TagMap.HIVE_RED, TagMap.CELL_REAR)));
        assertFalse(ShotRules.ownCell(Alliance.RED, HiveModel.cellTargetId(TagMap.HIVE_BLUE, TagMap.CELL_REAR)));
        assertFalse(ShotRules.ownCell(Alliance.RED, -1));
    }

    @Test
    public void g403AutoEnd() {
        ShotRules r = new ShotRules(ShotFixtures.freshParams());
        ShotTarget red = cell(TagMap.HIVE_RED);
        ShotInputs in = new ShotInputs();
        in.opModeKindCode = ShotRules.KIND_AUTO;
        in.matchPhaseCode = ShotRules.PHASE_RUNNING;
        in.timeLeftS = 5.0;
        assertEquals(FireReasons.SUB_NONE, r.check(in, Alliance.RED, red, BallType.POLLEN, null, 0));
        in.timeLeftS = 0.5;
        assertEquals(FireReasons.SUB_G403, r.check(in, Alliance.RED, red, BallType.POLLEN, null, 0));
        in.timeLeftS = 30.0;
        in.matchPhaseCode = ShotRules.PHASE_STOPPED;
        assertEquals(FireReasons.SUB_G403, r.check(in, Alliance.RED, red, BallType.POLLEN, null, 0));
    }

    @Test
    public void g404TeleOpEnd() {
        ShotRules r = new ShotRules(ShotFixtures.freshParams());
        ShotTarget red = cell(TagMap.HIVE_RED);
        assertEquals(FireReasons.SUB_NONE, r.check(tele(1.0), Alliance.RED, red, BallType.POLLEN, null, 0));
        assertEquals(FireReasons.SUB_G404, r.check(tele(0.2), Alliance.RED, red, BallType.POLLEN, null, 0));
        ShotInputs in = tele(50);
        in.matchPhaseCode = ShotRules.PHASE_STOPPED;
        assertEquals(FireReasons.SUB_G404, r.check(in, Alliance.RED, red, BallType.POLLEN, null, 0));
    }

    @Test
    public void g410UnlockWithTheMargin() {
        ShotParams p = ShotFixtures.freshParams();
        assertEquals(1.0, p.flowerUnlockMarginS, 0.0);
        ShotRules r = new ShotRules(p);
        ShotTarget lob = new ShotTarget();
        FlowerTarget.target(FlowerTarget.RED_WALL, p, lob);
        assertEquals(FireReasons.SUB_G410_LOB, r.check(tele(90), Alliance.RED, lob, BallType.OWN_NECTAR, null, 0));
        // 1:00 left is not yet unlocked with a 1 s margin; 0:59 is
        assertFalse(r.flowerUnlocked(tele(60.0)));
        assertEquals(FireReasons.SUB_G410_LOB, r.check(tele(60.0), Alliance.RED, lob, BallType.OWN_NECTAR, null, 0));
        assertTrue(r.flowerUnlocked(tele(59.0)));
        assertEquals(FireReasons.SUB_NONE, r.check(tele(59.0), Alliance.RED, lob, BallType.OWN_NECTAR, null, 0));
        // AUTO never unlocks the FLOWERs
        ShotInputs a = new ShotInputs();
        a.opModeKindCode = ShotRules.KIND_AUTO;
        a.matchPhaseCode = ShotRules.PHASE_RUNNING;
        a.timeLeftS = 10.0;
        assertFalse(r.flowerUnlocked(a));
        assertEquals(FireReasons.SUB_G410_LOB, r.check(a, Alliance.RED, lob, BallType.OWN_NECTAR, null, 0));
    }

    @Test
    public void theLobTakesOnlyOurOwnNectar() {
        ShotParams p = ShotFixtures.freshParams();
        ShotRules r = new ShotRules(p);
        ShotTarget lob = new ShotTarget();
        FlowerTarget.target(FlowerTarget.RED_WALL, p, lob);
        assertEquals(FireReasons.SUB_NONE, r.check(tele(59.0), Alliance.RED, lob, BallType.OWN_NECTAR, null, 0));
        for (BallType b : new BallType[] {BallType.POLLEN, BallType.OPPONENT_NECTAR, BallType.UNKNOWN, null}) {
            assertEquals("piece " + b, FireReasons.SUB_LOB_PIECE, r.check(tele(59.0), Alliance.RED, lob, b, null, 0));
        }
        // a HIVE shot takes any piece
        assertEquals(FireReasons.SUB_NONE,
                r.check(tele(59.0), Alliance.RED, cell(TagMap.HIVE_RED), BallType.UNKNOWN, null, 0));
    }

    @Test
    public void orderG417First() {
        ShotRules r = new ShotRules(ShotFixtures.freshParams());
        ShotTarget blue = cell(TagMap.HIVE_BLUE);
        assertEquals(FireReasons.SUB_G417, r.check(tele(0.1), Alliance.RED, blue, BallType.POLLEN, null, 0));
    }
}
