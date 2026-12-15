package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.junit.Test;

import java.util.Random;

/** Turret cable-wrap limit (soft +/-190, idle +/-185, hard stop +/-200); the soft limits cannot be tuned onto the stop. */
public class TurretWrapTest {
    @Test
    public void wrap180StaysInHalfOpenRange() {
        assertEquals(180.0, TurretWrap.wrap180(-180.0), 1e-9);
        assertEquals(-170.0, TurretWrap.wrap180(190.0), 1e-9);
        assertEquals(10.0, TurretWrap.wrap180(730.0), 1e-9);
    }

    @Test
    public void usesTheOverlapPastHalfATurnWhenItIsNearer() {
        TurretWrap.Target t = TurretWrap.choose(-175.0, 170.0, Turret.SOFT_LIMIT_DEG);
        assertEquals(185.0, t.angleDeg, 1e-9);
        assertFalse(t.flipping);
        t = TurretWrap.choose(-175.0, -100.0, Turret.SOFT_LIMIT_DEG);
        assertEquals(-175.0, t.angleDeg, 1e-9);
    }

    @Test
    public void unwindsTheLongWayWhenTheTargetIsPastTheLimit() {
        TurretWrap.Target t = TurretWrap.choose(-165.0, 185.0, Turret.IDLE_LIMIT_DEG);
        // 195 is past the idle limit: the turret must go round to -165.
        assertEquals(-165.0, t.angleDeg, 1e-9);
        assertTrue(t.flipping);
    }

    @Test
    public void neverCommandsPastTheLimit() {
        Random r = new Random(38063);
        for (int i = 0; i < 10000; i++) {
            double wanted = r.nextDouble() * 1440.0 - 720.0;
            double current = r.nextDouble() * 2 * Turret.SOFT_LIMIT_DEG - Turret.SOFT_LIMIT_DEG;
            double limit = r.nextBoolean() ? Turret.SOFT_LIMIT_DEG : Turret.IDLE_LIMIT_DEG;
            TurretWrap.Target t = TurretWrap.choose(wanted, current, limit);
            assertTrue(Math.abs(t.angleDeg) <= limit + 1e-9);
            assertTrue(Math.abs(t.angleDeg) < Turret.HARD_LIMIT_DEG);
            assertEquals(0.0, TurretWrap.wrap180(t.angleDeg - wanted), 1e-6);
        }
    }

    @Test
    public void shotAtZeroGoesRearward() {
        assertEquals(180.0, Math.abs(TurretWrap.turretForBearing(0.0)), 1e-9);
        assertEquals(0.0, TurretWrap.turretForBearing(180.0), 1e-9);
        assertEquals(Turret.SOFT_LIMIT_DEG, TurretWrap.clampSoft(500.0), 1e-9);
    }

    @Test
    public void tunedLimitsNeverReachTheHardStop() {
        double soft = Turret.SOFT_LIMIT_DEG;
        double idle = Turret.IDLE_LIMIT_DEG;
        try {
            Turret.SOFT_LIMIT_DEG = 250.0;  // a bad Kinetic tune, past the 200 deg stop
            Turret.IDLE_LIMIT_DEG = 300.0;
            double max = Turret.HARD_LIMIT_DEG - Turret.SOFT_MARGIN_DEG;
            assertEquals(max, TurretWrap.softLimit(), 1e-9);
            assertEquals(max, TurretWrap.idleLimit(), 1e-9);
            assertEquals(max, TurretWrap.clampSoft(500.0), 1e-9);
            assertEquals(-max, TurretWrap.clampSoft(-500.0), 1e-9);
            Random r = new Random(63);
            for (int i = 0; i < 5000; i++) {
                double wanted = r.nextDouble() * 1440.0 - 720.0;
                double current = r.nextDouble() * 2 * max - max;
                TurretWrap.Target t = TurretWrap.choose(wanted, current, 999.0);
                assertTrue(Math.abs(t.angleDeg) <= max + 1e-9);
            }
            Turret.SOFT_LIMIT_DEG = 170.0;
            Turret.IDLE_LIMIT_DEG = 185.0;  // idle may not exceed the soft limit
            assertEquals(170.0, TurretWrap.idleLimit(), 1e-9);
        } finally {
            Turret.SOFT_LIMIT_DEG = soft;
            Turret.IDLE_LIMIT_DEG = idle;
        }
    }

    /** The M5 turret ({@code subsystems/Turret}, which retired the skeleton TurretController) cuts outward power at the soft limit. */
    @Test
    public void turretCutsOutwardPowerAtTheSoftLimit() {
        org.firstinspires.ftc.teamcode.subsystems.Turret t = new org.firstinspires.ftc.teamcode.subsystems.Turret(null);
        double tw = 0.040;
        double l = TurretWrap.softLimit();
        assertEquals(0.0, t.taper(0.5, l, 0.0, tw), 1e-9);
        assertTrue(t.taper(-0.5, l, 0.0, tw) < 0.0);
        assertEquals(0.0, t.taper(-0.5, -l, 0.0, tw), 1e-9);
        assertTrue(t.taper(0.5, -l, 0.0, tw) > 0.0);
        assertEquals(0.3, t.taper(0.3, 0.0, 0.0, tw), 1e-9);
        assertEquals("an unknown angle gets no power", 0.0, t.taper(0.3, Double.NaN, 0.0, tw), 1e-9);
        double soft = Turret.SOFT_LIMIT_DEG;
        try {
            Turret.SOFT_LIMIT_DEG = 250.0;
            // the limit is clamped inside the hard stop, so a raised soft limit still cuts at the clamped limit
            assertEquals(0.0, t.taper(0.5, 195.0, 0.0, tw), 1e-9);
        } finally {
            Turret.SOFT_LIMIT_DEG = soft;
        }
    }
}
