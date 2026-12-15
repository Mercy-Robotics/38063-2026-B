package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.junit.Test;

/**
 * Feasibility (SHOT-PHYSICS.md 9.4, 10; M4-PLAN.md 1.1): the hood outside its range, the wheel out of range, the turret
 * past its soft limit, and a low entry angle each alone give NO_SOLUTION with its NoShotReason bit (the low entry angle
 * is OFF_AXIS, docs/m4 handoffs); a solution inside every limit is feasible.
 */
public class MovingShotFeasibilityTest {
    private static final double DEG = Math.PI / 180.0;

    private static MovingShotSolverTest.Rig rig(ShotParams p) {
        MovingShotSolverTest.Rig r = new MovingShotSolverTest.Rig(p, false).at(2.0, 0.0, 0.3);
        r.hive.target(Alliance.RED, 0L, r.in.target); // the target carries the changed limits
        return r;
    }

    private static void refusedWith(MovingShotSolverTest.Rig r, int bit) {
        ShotSolution s = r.loop();
        assertFalse(s.feasible);
        assertTrue(NoShotReason.name(bit) + " in " + s.noShotBits, (s.noShotBits & bit) != 0);
        // refused, never clamped (9.7): no wheel command yet, the hood held mid-range, not driven to a stop
        assertEquals(0.0, s.wheelRadPerS, 0.0);
        assertEquals(0.5 * (QbConfig.Hood.SOFT_LOW_RAD + QbConfig.Hood.SOFT_HIGH_RAD), s.hoodRad, 1e-12);
    }

    @Test
    public void baselineIsFeasible() {
        MovingShotSolverTest.Rig r = rig(ShotFixtures.freshParams());
        ShotSolution s = r.settleLoops(2);
        assertTrue(s.feasible);
        assertTrue(s.hoodRad >= QbConfig.Hood.SOFT_LOW_RAD && s.hoodRad <= QbConfig.Hood.SOFT_HIGH_RAD);
        assertTrue(Math.abs(s.turretRad) <= QbConfig.Turret.SOFT_LIMIT_RAD);
    }

    @Test
    public void hoodBelowItsRange() {
        ShotParams p = ShotFixtures.freshParams();
        p.dalphaPollenRad = 45 * DEG; // every launch angle needs a hood under the low stop
        refusedWith(rig(p), NoShotReason.HOOD_LIMIT_LOW);
    }

    @Test
    public void hoodAboveItsRange() {
        ShotParams p = ShotFixtures.freshParams();
        p.dalphaPollenRad = -70 * DEG; // every launch angle needs a hood over the high stop
        refusedWith(rig(p), NoShotReason.HOOD_LIMIT_HIGH);
    }

    @Test
    public void wheelOutOfRange() {
        ShotParams p = ShotFixtures.freshParams();
        p.wheelMaxFrac = 0.10;
        refusedWith(rig(p), NoShotReason.WHEEL_LIMIT);
        // a flat battery lowers the ceiling too
        MovingShotSolverTest.Rig r = rig(ShotFixtures.freshParams());
        r.in.batteryV = 1.0;
        refusedWith(r, NoShotReason.WHEEL_LIMIT);
    }

    @Test
    public void lowEntryAngle() {
        ShotParams p = ShotFixtures.freshParams();
        p.betaMinRad = 89 * DEG;
        refusedWith(rig(p), NoShotReason.OFF_AXIS);
    }

    @Test
    public void turretPastItsSoftLimit() {
        MovingShotSolverTest.Rig r = rig(ShotFixtures.freshParams());
        double want = QbConfig.Turret.SOFT_LIMIT_RAD - 0.3 * DEG;
        r.in.turretRad = want;
        // turn the robot until the command sits just inside the soft limit
        for (int i = 0; i < 8; i++) {
            ShotSolution s = r.loop();
            assertTrue(s.feasible);
            r.in.thetaRad -= want - s.turretRad;
            r.settle();
            r.in.turretRad = want; // the turret parked there, so the unwrap keeps this side
            r.in.turretRateRadPerS = 0.0;
        }
        ShotSolution s = r.loop();
        assertTrue(s.feasible);
        assertEquals(want, s.turretRad, 0.1 * DEG);
        // a nudge of +0.5 deg would carry it past: refused
        r.settle();
        r.in.turretRad = want;
        r.in.turretRateRadPerS = 0.0;
        r.solver.setNudge(MovingShotSolver.SLOT_POLLEN, 0.0, 0.5 * DEG);
        s = r.loop();
        assertFalse(s.feasible);
        assertTrue((s.noShotBits & NoShotReason.TURRET_LIMIT) != 0);
    }
}
