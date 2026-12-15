package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.junit.Test;

/**
 * FlowerTarget (SHOT-PHYSICS.md 7.5, 7.6; M4-PLAN.md G8, G9): the lob cylinder from FieldConfig keys only; the G410
 * path conflict for NECTAR arcs near a FLOWER axis below the path height before the unlock; the lob refused while the
 * ring depth is unmeasured or the bench gate is unrecorded.
 */
public class FlowerTargetTest {
    @Test
    public void cylinderFromFieldConfigKeysOnly() {
        ShotParams p = ShotFixtures.freshParams();
        double[] ax = {FieldConfig.FLOWER_RED_WALL_AXIS_X_M, FieldConfig.FLOWER_REAR_AXIS_X_M,
                FieldConfig.FLOWER_BLUE_WALL_AXIS_X_M, FieldConfig.FLOWER_AUDIENCE_AXIS_X_M};
        double[] ay = {FieldConfig.FLOWER_RED_WALL_AXIS_Y_M, FieldConfig.FLOWER_REAR_AXIS_Y_M,
                FieldConfig.FLOWER_BLUE_WALL_AXIS_Y_M, FieldConfig.FLOWER_AUDIENCE_AXIS_Y_M};
        for (int i = 0; i < FlowerTarget.COUNT; i++) {
            ShotTarget t = new ShotTarget();
            assertTrue(FlowerTarget.target(i, p, t));
            assertEquals(ShotTarget.KIND_FLOWER_TOP, t.kind);
            assertEquals(FlowerTarget.ID_BASE + i, t.id);
            assertEquals(ax[i], t.origin.x, 0.0);
            assertEquals(ay[i], t.origin.y, 0.0);
            assertEquals(FieldConfig.FLOWER_TOP_RING_TOP_M, t.origin.z, 0.0);
            assertEquals(FieldConfig.FLOWER_TOP_RING_TOP_M, t.ringTopZM, 0.0);
            assertEquals(0.5 * FieldConfig.FLOWER_TOP_OPENING_M, t.ringRadiusM, 0.0);
            assertEquals(FieldConfig.FLOWER_TOP_RING_DEPTH_M, t.ringDepthM, 0.0);
            assertEquals(FieldConfig.FLOWER_BACKSTOP_HEIGHT_M, t.backstopHeightM, 0.0);
            assertEquals(1.0, t.normal.z, 0.0);
            // the aim sits LOB_AIM_LONG_M toward the wall (the backstop side), never outside the opening
            double off = Math.hypot(t.aim.x - t.origin.x, t.aim.y - t.origin.y);
            assertEquals(p.lobAimLongM, off, 1e-12);
            assertTrue(off < t.ringRadiusM);
            assertEquals(p.lobDescentMinRad, t.descentMinRad, 0.0);
            // the axis lies one axis-from-wall distance inside its wall
            double toWall = Math.min(Math.min(t.origin.x, FieldConfig.FIELD_SIZE_M - t.origin.x),
                    Math.min(t.origin.y, FieldConfig.FIELD_SIZE_M - t.origin.y));
            assertEquals(FieldConfig.FLOWER_AXIS_FROM_WALL_M, toWall, 1e-9);
            // toward the wall: the aim is nearer the wall than the axis
            double aimToWall = Math.min(Math.min(t.aim.x, FieldConfig.FIELD_SIZE_M - t.aim.x),
                    Math.min(t.aim.y, FieldConfig.FIELD_SIZE_M - t.aim.y));
            assertTrue(aimToWall < toWall);
        }
        ShotTarget t = new ShotTarget();
        assertFalse(FlowerTarget.target(-1, p, t));
        assertFalse(FlowerTarget.target(FlowerTarget.COUNT, p, t));
        p.flowerLobEnabled = false;
        assertFalse(FlowerTarget.target(0, p, t));
        assertFalse(t.valid);
    }

    /** A straight descending arc that passes over (x, y) from z0 to z1. */
    private static float[] arcThrough(double x, double y, double z0, double z1) {
        float[] a = new float[3 * 10];
        for (int i = 0; i < 10; i++) {
            double f = i / 9.0;
            a[3 * i] = (float) (x - 0.5 + f);
            a[3 * i + 1] = (float) y;
            a[3 * i + 2] = (float) (z0 + (z1 - z0) * f);
        }
        return a;
    }

    @Test
    public void nectarArcNearAnAxisBelowThePathHeightBeforeTheUnlock() {
        ShotParams p = ShotFixtures.freshParams();
        assertEquals(0.15, p.flowerPathRadiusM, 0.0);
        assertEquals(0.70, p.flowerPathZM, 0.0);
        double x = FieldConfig.FLOWER_REAR_AXIS_X_M;
        double y = FieldConfig.FLOWER_REAR_AXIS_Y_M;
        // passes within 0.10 m of the axis while descending through 0.6 m
        float[] low = arcThrough(x, y - 0.10, 0.75, 0.45);
        assertTrue(FlowerTarget.pathConflict(low, 10, BallType.OWN_NECTAR, false, p));
        assertTrue(FlowerTarget.pathConflict(low, 10, BallType.OPPONENT_NECTAR, false, p));
        assertTrue("an untyped ball is checked", FlowerTarget.pathConflict(low, 10, BallType.UNKNOWN, false, p));
        assertFalse("POLLEN is not limited", FlowerTarget.pathConflict(low, 10, BallType.POLLEN, false, p));
        assertFalse("unlocked", FlowerTarget.pathConflict(low, 10, BallType.OWN_NECTAR, true, p));
        // 0.20 m to the side: clear
        assertFalse(FlowerTarget.pathConflict(arcThrough(x, y - 0.20, 0.75, 0.45), 10, BallType.OWN_NECTAR, false, p));
        // above the path height: clear
        assertFalse(FlowerTarget.pathConflict(arcThrough(x, y - 0.10, 1.2, 0.8), 10, BallType.OWN_NECTAR, false, p));
        // rising (not descending) near the axis: clear
        assertFalse(FlowerTarget.pathConflict(arcThrough(x, y - 0.10, 0.3, 0.6), 10, BallType.OWN_NECTAR, false, p));
    }

    @Test
    public void ruleLockFlowerPathConflictThroughShotRules() {
        ShotParams p = ShotFixtures.freshParams();
        ShotRules rules = new ShotRules(p);
        HiveModel hive = new HiveModel();
        hive.assume(TagMap.HIVE_RED, true);
        ShotTarget cell = new ShotTarget();
        hive.target(Alliance.RED, 0L, cell);
        ShotInputs in = new ShotInputs();
        in.opModeKindCode = ShotRules.KIND_TELEOP;
        in.matchPhaseCode = ShotRules.PHASE_RUNNING;
        in.timeLeftS = 90.0;
        float[] low = arcThrough(FieldConfig.FLOWER_RED_WALL_AXIS_X_M + 0.05, FieldConfig.FLOWER_RED_WALL_AXIS_Y_M,
                0.65, 0.40);
        assertEquals(FireReasons.SUB_FLOWER_PATH_CONFLICT,
                rules.check(in, Alliance.RED, cell, BallType.OWN_NECTAR, low, 10));
        assertEquals(FireReasons.SUB_NONE, rules.check(in, Alliance.RED, cell, BallType.POLLEN, low, 10));
        in.timeLeftS = 30.0;
        assertEquals(FireReasons.SUB_NONE, rules.check(in, Alliance.RED, cell, BallType.OWN_NECTAR, low, 10));
    }

    @Test
    public void lobRefusedUntilRingDepthAndBench() {
        ShotParams p = ShotFixtures.freshParams();
        // the committed field data leaves flower.topRingDepth unmeasured
        boolean listed = false;
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            listed |= "flower.topRingDepth".equals(FieldConfig.unmeasuredKey(i));
        }
        assertTrue(listed);
        assertFalse(FlowerTarget.ringDepthMeasured());
        assertEquals(FireReasons.SUB_RING_DEPTH, FlowerTarget.lobBlockSub(p, false));
        p.lobBenchPassed = false;
        assertEquals(FireReasons.SUB_LOB_BENCH, FlowerTarget.lobBlockSub(p, true));
        p.lobBenchPassed = true;
        assertEquals(FireReasons.SUB_NONE, FlowerTarget.lobBlockSub(p, true));
        // through the gate
        FireGate g = new FireGate(FireGateTest.params());
        ShotInputs in = FireGateTest.healthy();
        FlowerTarget.target(FlowerTarget.REAR, p, in.target);
        in.piece = BallType.OWN_NECTAR;
        ShotSolution s = FireGateTest.solution(in);
        FireReasons out = new FireReasons();
        g.ctx.ringDepthMeasured = FlowerTarget.ringDepthMeasured();
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.UNCALIBRATED));
        assertEquals(FireReasons.SUB_RING_DEPTH, out.subOf(FireReason.UNCALIBRATED));
    }
}
