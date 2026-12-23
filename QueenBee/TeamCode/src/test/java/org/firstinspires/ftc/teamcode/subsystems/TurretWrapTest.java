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
        TurretWrap.Target t = TurretWrap.choose(-175.0, 170.0, TurretWrap.SOFT_LIMIT_DEG);
        assertEquals(185.0, t.angleDeg, 1e-9);
        assertFalse(t.flipping);
        t = TurretWrap.choose(-175.0, -100.0, TurretWrap.SOFT_LIMIT_DEG);
        assertEquals(-175.0, t.angleDeg, 1e-9);
    }

    @Test
    public void unwindsTheLongWayWhenTheTargetIsPastTheLimit() {
        TurretWrap.Target t = TurretWrap.choose(-165.0, 185.0, TurretWrap.IDLE_LIMIT_DEG);
        // 195 is past the idle limit: the turret must go round to -165.
        assertEquals(-165.0, t.angleDeg, 1e-9);
        assertTrue(t.flipping);
    }

    @Test
    public void neverCommandsPastTheLimit() {
        Random r = new Random(38063);
        for (int i = 0; i < 10000; i++) {
            double wanted = r.nextDouble() * 1440.0 - 720.0;
            double current = r.nextDouble() * 2 * TurretWrap.SOFT_LIMIT_DEG - TurretWrap.SOFT_LIMIT_DEG;
            double limit = r.nextBoolean() ? TurretWrap.SOFT_LIMIT_DEG : TurretWrap.IDLE_LIMIT_DEG;
            TurretWrap.Target t = TurretWrap.choose(wanted, current, limit);
            assertTrue(Math.abs(t.angleDeg) <= limit + 1e-9);
            assertTrue(Math.abs(t.angleDeg) < TurretWrap.HARD_LIMIT_DEG);
            assertEquals(0.0, TurretWrap.wrap180(t.angleDeg - wanted), 1e-6);
        }
    }

    @Test
    public void shotAtZeroGoesRearward() {
        assertEquals(180.0, Math.abs(TurretWrap.turretForBearing(0.0)), 1e-9);
        assertEquals(0.0, TurretWrap.turretForBearing(180.0), 1e-9);
        assertEquals(TurretWrap.SOFT_LIMIT_DEG, TurretWrap.clampSoft(500.0), 1e-9);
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
    }
}
