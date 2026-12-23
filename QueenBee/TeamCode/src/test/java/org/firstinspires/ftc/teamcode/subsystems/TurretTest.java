package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LinkWatch;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.junit.Test;

/**
 * Turret (M5-PLAN.md 1.1 SUPER row; KINETIC-PLAN.md 11.2): the Kinetic TURRET control, not continuous, soft limits
 * -190..190, TurretWrap's choice, the field-lock feedforward (clamped at SOTM_MAX_TURRET_RATE_FRAC plus 0.1), the
 * T_WORST taper (longer while the EH is lost), never past +/-190 deg, no power without a valid zero except the
 * re-home's POWER. Replaces TurretController. Moves the TurretHomingTest taper case.
 */
public class TurretTest {
    private static final double CPD = Turret.COUNTS_PER_DEG;

    private static long raw(double deg) {
        return Math.round(deg * CPD);
    }

    @Test
    public void itIsAKineticTurretThroughThePort() {
        CountingKineticPort port = new CountingKineticPort();
        Turret t = Turret.create(port);
        assertEquals(1, port.mechanismControls);
        assertEquals(KineticMechanismControl.Type.TURRET, t.control().type());
    }

    @Test
    public void chooseStaysInsideTheSoftLimits() {
        for (double want = -720.0; want <= 720.0; want += 7.0) {
            for (double cur = -190.0; cur <= 190.0; cur += 19.0) {
                double c = Turret.chooseDeg(want, cur, 190.0);
                assertTrue(want + " from " + cur + " -> " + c, Math.abs(c) <= 190.0 + 1e-9);
                assertEquals(0.0, TurretWrap.wrap180(c - want), 1e-6 + (Math.abs(c) >= 190.0 - 1e-9 ? 360 : 0));
            }
        }
        assertEquals("the nearer of the two wraps", 170.0, Turret.chooseDeg(-190.0, 150.0, 190.0), 1e-9);
        assertEquals(-170.0, Turret.chooseDeg(190.0, -150.0, 190.0), 1e-9);
    }

    @Test
    public void positionNeedsAValidZero() {
        Turret t = new Turret(null);
        t.track(Math.toRadians(30.0), 0.0, 0.0);
        assertEquals(0.0, t.update(raw(0.0), 0.0, 0.0, false, 12.0, 0.02), 0.0);
        assertTrue(t.update(raw(0.0), 0.0, 0.0, true, 12.0, 0.02) > 0.0);
    }

    @Test
    public void theRehomePowerPassesWithoutAZero() {
        Turret t = new Turret(null);
        t.power(-0.2);
        assertEquals(-0.2, t.update(raw(0.0), 0.0, 0.0, false, 12.0, 0.02), 1e-12);
        t.power(5.0);
        assertEquals(t.maxPower, t.update(raw(0.0), 0.0, 0.0, false, 12.0, 0.02), 1e-12);
    }

    @Test
    public void neverPushesPastTheSoftLimit() {
        Turret t = new Turret(null);
        t.power(1.0);
        assertEquals(0.0, t.update(raw(190.0), 0.0, 0.0, true, 12.0, 0.02), 0.0);
        t.power(-1.0);
        assertEquals(0.0, t.update(raw(-190.0), 0.0, 0.0, true, 12.0, 0.02), 0.0);
        assertTrue("away from the limit is fine", t.update(raw(190.0), 0.0, 0.0, true, 12.0, 0.02) < 0.0);
    }

    @Test
    public void theTaperSlowsTheTurretNearALimit() {
        Turret t = new Turret(null);
        double far = t.speedLimitDegPerS(0.0, true, t.tWorstS());
        double near = t.speedLimitDegPerS(190.0 - t.taperZoneDeg / 2.0, true, t.tWorstS());
        assertTrue(near <= t.taperMaxDegPerS + 1e-9);
        assertTrue(far > near);
        assertEquals(t.taperMaxDegPerS / Turret.TOP_DEG_PER_S, t.taper(1.0, 190.0 - t.taperZoneDeg / 2.0, 0.0,
                t.tWorstS()), 1e-9);
        assertEquals("already faster than the limit: coast", 0.0, t.taper(1.0, 185.0, 200.0, t.tWorstS()), 0.0);
        assertEquals(0.0, t.taper(1.0, Double.NaN, 0.0, t.tWorstS()), 0.0);
    }

    @Test
    public void anEhLossLengthensTWorst() {
        Turret t = new Turret(null);
        double base = t.tWorstS();
        t.ehLost(true);
        assertEquals(base + LinkWatch.PROBE_MAX_MS / 1000.0, t.tWorstS(), 1e-12);
        assertTrue(t.speedLimitDegPerS(150.0, true, t.tWorstS()) <= t.speedLimitDegPerS(150.0, true, base));
    }

    @Test
    public void theFieldLockFeedforwardIsClamped() {
        Turret t = new Turret(null);
        t.kV = 12.0 / Turret.TOP_DEG_PER_S;
        t.track(0.0, 0.0, Math.toRadians(60.0));
        t.update(raw(0.0), 0.0, 0.0, true, 12.0, 0.02);
        double ff = t.lastFeedforward();
        assertTrue("counter-rotates against the yaw", ff < 0.0);
        assertEquals(-((t.kV + t.kD) * 60.0 + t.kS) / 12.0, ff, 1e-9);
        t.track(0.0, 0.0, Math.toRadians(10_000.0));
        t.update(raw(0.0), 0.0, 0.0, true, 12.0, 0.02);
        double cap = ((t.kV + t.kD) * Turret.TOP_DEG_PER_S * (t.sotmMaxTurretRateFrac + 0.1) + t.kS) / 12.0;
        assertEquals(-Math.min(t.maxPower, cap), t.lastFeedforward(), 1e-9);
    }

    @Test
    public void badInputsTurnItOff() {
        Turret t = new Turret(null);
        t.track(Double.NaN, 0.0, 0.0);
        assertEquals(Turret.Mode.OFF, t.mode());
        t.track(0.1, Double.NaN, Double.POSITIVE_INFINITY);
        assertEquals(Turret.Mode.POSITION, t.mode());
        t.update(raw(0.0), 0.0, Double.NaN, true, Double.NaN, 0.02);
        assertTrue(Math.abs(t.lastPower()) <= 1.0);
        t.off();
        assertEquals(0.0, t.update(raw(0.0), 0.0, 0.0, true, 12.0, 0.02), 0.0);
    }

    @Test
    public void fieldLockMapsABearingToTheTurret() {
        assertEquals(TurretWrap.turretForBearing(90.0), Turret.fieldLockDeg(Math.toRadians(90.0), 0.0), 1e-9);
        assertEquals(TurretWrap.turretForBearing(0.0), Turret.fieldLockDeg(Math.toRadians(90.0), Math.toRadians(90.0)),
                1e-9);
    }
}
