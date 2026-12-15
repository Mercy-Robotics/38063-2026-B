package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * Override scope (SHOT-PHYSICS.md 12.3, S6; M4-PLAN.md 1.1, G15): each override clears exactly one named reason;
 * {@code HAND_SHOT_IGNORES_FIX} clears only {@code NO_RECENT_FIX}; nothing clears {@code HOLD_FIRE} or
 * {@code RULE_LOCK}.
 */
public class FireOverrideScopeTest {
    private static final double DEG = Math.PI / 180.0;

    /** Inputs that trip three reasons at once: a stale fix, a tilt, and a low battery. */
    private static ShotInputs threeBad() {
        ShotInputs in = FireGateTest.healthy();
        in.fixAgeS = 4.0;
        in.pitchRad = 9 * DEG;
        in.batteryV = 9.0;
        return in;
    }

    @Test
    public void eachOverrideClearsOnlyItsReason() {
        FireReason[] reasons = {FireReason.NO_RECENT_FIX, FireReason.TILTED, FireReason.LOW_BATTERY};
        for (FireReason cleared : reasons) {
            ShotParams p = FireGateTest.params();
            ShotInputs in = threeBad();
            FireGate g = new FireGate(p);
            g.ctx.override = cleared;
            FireReasons out = new FireReasons();
            g.evaluate(in, FireGateTest.solution(in), FireMode.AIM_ASSIST, Double.NaN, out);
            assertFalse(cleared.name(), out.isBlocked(cleared));
            assertEquals(cleared.name(), 2, out.count());
            for (FireReason r : reasons) {
                if (r != cleared) {
                    assertTrue(cleared + " must leave " + r, out.isBlocked(r));
                }
            }
            assertFalse(out.permit);
        }
    }

    @Test
    public void handShotIgnoresFixClearsOnlyNoRecentFix() {
        ShotParams p = FireGateTest.params();
        p.handShotIgnoresFix = true;
        ShotInputs in = FireGateTest.healthy();
        in.fixAgeS = 4.0;
        in.ehLost = true;
        in.turretZeroValid = false;
        FireGate g = new FireGate(p);
        FireReasons out = new FireReasons();
        g.evaluate(in, new ShotSolution(), FireMode.HAND_SHOT, Double.NaN, out);
        assertFalse(out.isBlocked(FireReason.NO_RECENT_FIX));
        assertTrue(out.isBlocked(FireReason.EH_LOST));
        assertTrue(out.isBlocked(FireReason.ZERO_INVALID));
        assertEquals(2, out.count());
        // it never touches the solver modes
        ShotInputs a = FireGateTest.healthy();
        a.fixAgeS = 4.0;
        g.evaluate(a, FireGateTest.solution(a), FireMode.AIM_ASSIST, Double.NaN, out);
        assertTrue(out.isBlocked(FireReason.NO_RECENT_FIX));
        // nor an untrusted pose (it clears the reason, so check the hand shot permits and the sub-reason is gone)
        ShotInputs b = FireGateTest.healthy();
        b.fixAgeS = 4.0;
        g.evaluate(b, new ShotSolution(), FireMode.HAND_SHOT, Double.NaN, out);
        assertTrue(out.permit);
        assertEquals(FireReasons.SUB_NONE, out.subOf(FireReason.NO_RECENT_FIX));
    }

    @Test
    public void holdFireAndRuleLockCannotBeOverridden() {
        for (FireReason locked : new FireReason[]{FireReason.HOLD_FIRE, FireReason.RULE_LOCK}) {
            ShotParams p = FireGateTest.params();
            ShotInputs in = FireGateTest.healthy();
            in.holdFire = locked == FireReason.HOLD_FIRE;
            FireGate g = new FireGate(p);
            if (locked == FireReason.RULE_LOCK) {
                g.ctx.ruleLockSub = FireReasons.SUB_G410_LOB;
            }
            g.ctx.override = locked;
            FireReasons out = new FireReasons();
            g.evaluate(in, FireGateTest.solution(in), FireMode.AIM_ASSIST, Double.NaN, out);
            assertTrue(locked.name(), out.isBlocked(locked));
            assertFalse(out.permit);
        }
    }

    @Test
    public void overrideOfMissTooBigClearsOnlyThat() {
        ShotParams p = FireGateTest.params();
        ShotInputs in = FireGateTest.healthy();
        in.turretRad = QbConfig.Turret.SOFT_LIMIT_RAD - 1 * DEG;
        ShotSolution s = FireGateTest.solution(in);
        s.pMake = 0.2;
        FireGate g = new FireGate(p);
        g.ctx.override = FireReason.MISS_TOO_BIG;
        FireReasons out = new FireReasons();
        g.evaluate(in, s, FireMode.AIM_ASSIST, Double.NaN, out);
        assertFalse(out.isBlocked(FireReason.MISS_TOO_BIG));
        assertTrue(out.isBlocked(FireReason.TURRET_CLAMPED));
        assertEquals(1, out.count());
    }
}
