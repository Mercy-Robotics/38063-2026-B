package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Turret;
import org.junit.Test;

import java.util.Random;

public class TurretWrapTest {
    @Test
    public void wrap180StaysInHalfOpenRange() {
        assertEquals(180.0, TurretWrap.wrap180(-180.0), 1e-9);
        assertEquals(-170.0, TurretWrap.wrap180(190.0), 1e-9);
        assertEquals(10.0, TurretWrap.wrap180(730.0), 1e-9);
    }

    @Test
    public void usesTheOverlapPastHalfATurnWhenItIsNearer() {
        assertEquals(185.0, TurretWrap.choose(-175.0, 170.0, 190.0), 1e-9);
        assertEquals(-175.0, TurretWrap.choose(-175.0, -100.0, 190.0), 1e-9);
        assertEquals(170.0, TurretWrap.choose(-190.0, 150.0, 190.0), 1e-9);
        assertEquals(-170.0, TurretWrap.choose(190.0, -150.0, 190.0), 1e-9);
    }

    @Test
    public void unwindsTheLongWayWhenTheTargetIsPastTheLimit() {
        // 195 is past the limit: the turret must go round to -165
        assertEquals(-165.0, TurretWrap.choose(-165.0, 185.0, 190.0), 1e-9);
    }

    @Test
    public void neverCommandsPastTheLimit() {
        Random r = new Random(38063);
        for (int i = 0; i < 10000; i++) {
            double wanted = r.nextDouble() * 1440.0 - 720.0;
            double current = r.nextDouble() * 2 * TurretWrap.SOFT_LIMIT_DEG - TurretWrap.SOFT_LIMIT_DEG;
            double limit = r.nextBoolean() ? TurretWrap.SOFT_LIMIT_DEG : 185.0;
            double a = TurretWrap.choose(wanted, current, limit);
            assertTrue(Math.abs(a) <= limit + 1e-9);
            assertEquals(0.0, TurretWrap.wrap180(a - wanted), 1e-6);
        }
    }

    @Test
    public void shotAtZeroGoesRearward() {
        assertEquals(180.0, Math.abs(TurretWrap.turretForBearing(0.0)), 1e-9);
        assertEquals(0.0, TurretWrap.turretForBearing(180.0), 1e-9);
    }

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
