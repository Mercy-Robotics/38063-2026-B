package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.junit.Test;

/**
 * Refusals (SHOT-PHYSICS.md 9.4, 10; M4-PLAN.md 1.1): out of range is refused, never clamped; the wrong side of the
 * CELL, the descent and arrival windows, no target, and non-finite inputs each refuse with their bit; a refusal writes
 * no command and keeps no warm start.
 */
public class ShotRefusalTest {
    private static final double DEG = Math.PI / 180.0;

    private static void refused(ShotSolution s, int bit) {
        assertFalse(s.feasible);
        assertTrue(NoShotReason.name(bit) + " in " + s.noShotBits, (s.noShotBits & bit) != 0);
        // refused, never clamped (9.7): no wheel command yet, the hood held mid-range, the turret along the bearing
        assertEquals(0.0, s.wheelRadPerS, 0.0);
        assertEquals(0.5 * (QbConfig.Hood.SOFT_LOW_RAD + QbConfig.Hood.SOFT_HIGH_RAD), s.hoodRad, 1e-12);
        assertTrue(Math.abs(s.turretRad) <= QbConfig.Turret.SOFT_LIMIT_RAD);
    }

    @Test
    public void tooFarIsRefusedNotClamped() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(5.5, 0.0, 0.0);
        ShotSolution s = r.loop();
        assertFalse(s.feasible);
        assertTrue((s.noShotBits & (NoShotReason.OUT_OF_RANGE_FAR | NoShotReason.OUT_OF_SURFACE)) != 0);
        assertEquals(0.0, s.wheelRadPerS, 0.0);
    }

    @Test
    public void tooNearIsRefused() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(0.2, 0.0, 0.0);
        ShotSolution s = r.loop();
        assertFalse(s.feasible);
        assertTrue((s.noShotBits & (NoShotReason.OUT_OF_RANGE_NEAR | NoShotReason.OUT_OF_SURFACE)) != 0);
    }

    @Test
    public void wrongSideOfTheCell() {
        // behind the CELL (beyond the pivot plane): the ball would hit the back of the opening
        refused(new MovingShotSolverTest.Rig().at(2.0, Math.PI, 0.0).loop(), NoShotReason.WRONG_SIDE);
    }

    @Test
    public void offTheApproachLimit() {
        refused(new MovingShotSolverTest.Rig().at(2.0, 70 * DEG, 0.0).loop(), NoShotReason.OFF_AXIS);
    }

    @Test
    public void descentWindow() {
        ShotParams p = ShotFixtures.freshParams();
        p.descentMinRad = 80 * DEG;
        p.descentMaxRad = 85 * DEG;
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig(p, false).at(2.0, 0.0, 0.0);
        r.hive.target(Alliance.RED, 0L, r.in.target);
        refused(r.loop(), NoShotReason.DESCENT);
    }

    @Test
    public void arrivalLimit() {
        ShotParams p = ShotFixtures.freshParams();
        p.arriveMaxMps = 0.5;
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig(p, false).at(2.0, 0.0, 0.0);
        r.hive.target(Alliance.RED, 0L, r.in.target);
        refused(r.loop(), NoShotReason.ARRIVAL);
    }

    @Test
    public void noTargetAndNonFiniteInputs() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.in.target.valid = false;
        ShotSolution n = r.loop();
        assertFalse(n.feasible);
        assertEquals(NoShotReason.NO_TARGET, n.noShotBits);
        MovingShotSolverTest.Rig q = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        q.in.xM = Double.NaN;
        ShotSolution s = q.loop();
        assertFalse(s.feasible);
        assertTrue(s.noShotBits != 0);
        MovingShotSolverTest.Rig v = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        v.in.vxMps = Double.POSITIVE_INFINITY;
        s = v.loop();
        assertFalse(s.feasible);
    }

    @Test
    public void aRefusalKeepsNoWarmStart() {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig().at(2.0, 0.0, 0.0);
        r.settleLoops(2);
        r.in.target.valid = false;
        r.loop();
        r.hive.target(Alliance.RED, 0L, r.in.target);
        ShotSolution s = r.loop();
        assertTrue(s.coldStart);
    }
}
