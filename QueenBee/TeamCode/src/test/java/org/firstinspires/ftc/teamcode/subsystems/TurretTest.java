package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LinkWatch;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.junit.Test;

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
        assertEquals(near / t.freeDegPerS, t.taper(1.0, 190.0 - t.taperZoneDeg / 2.0, 0.0,
                t.tWorstS()), 1e-9);
        assertEquals("already faster than the limit: coast", 0.0, t.taper(1.0, 185.0, 200.0, t.tWorstS()), 0.0);
        assertEquals(0.0, t.taper(1.0, Double.NaN, 0.0, t.tWorstS()), 0.0);
    }

    /** Full power toward a limit from any angle, with an instant speed-up and the slowest loop: inside the soft limit. */
    @Test
    public void theWorstLoopStaysInsideTheSoftLimit() {
        for (boolean lost : new boolean[] {false, true}) {
            for (double top : new double[] {Turret.TOP_DEG_PER_S, 507.0}) {
                for (double loopS : new double[] {0.01, 0.02, 0.04}) {
                    for (double start = 0.0; start < 190.0; start += 0.7) {
                        for (int dir = -1; dir <= 1; dir += 2) {
                            Turret t = new Turret(null);
                            t.ehLost(lost);
                            double a = dir * start;
                            double v = 0.0;
                            for (int k = 0; k < 400; k++) {
                                double want = Math.abs(t.taper(dir, a, dir * v, t.tWorstS())) * top;
                                v = Math.max(want, v - t.brakeDegPerS2 * loopS);
                                a += dir * v * loopS;
                                assertTrue(top + " deg/s, " + loopS + " s loop, from " + dir * start + ": " + a,
                                        Math.abs(a) <= TurretWrap.softLimit() + 0.5);
                                if (v < 0.01) {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    /** The one stall before the Expansion Hub is known lost, at the speed the normal limit allows. */
    @Test
    public void theFirstFailedHubReadStaysShortOfTheHardStop() {
        Turret t = new Turret(null);
        for (double a = 0.0; a < 190.0; a += 0.5) {
            double v = t.taper(1.0, a, 0.0, t.tWorstS()) * 507.0;
            double end = a + v * (t.loopWorstS + t.ehProbeMaxS) + v * v / (2.0 * t.brakeDegPerS2);
            assertTrue("from " + a + " ends at " + end, end < Turret.HARD_STOP_DEG);
        }
    }

    @Test
    public void anEhLossLengthensTWorst() {
        Turret t = new Turret(null);
        double base = t.tWorstS();
        t.ehLost(true);
        assertEquals(base + LinkWatch.PROBE_STALL_S, t.tWorstS(), 1e-12);
        assertTrue(t.speedLimitDegPerS(150.0, true, t.tWorstS()) <= t.speedLimitDegPerS(150.0, true, base));
        // a 113 ms probe on top of the longest loop, then braking: it comes to rest short of the hard stops
        double runS = t.loopWorstS + 0.113;
        for (double a = 0.0; a < Turret.HARD_STOP_DEG; a += 0.5) {
            double hi = t.speedLimitDegPerS(a, true, t.tWorstS());
            double lo = t.speedLimitDegPerS(-a, false, t.tWorstS());
            assertTrue("at " + a, a + hi * runS + hi * hi / (2.0 * t.brakeDegPerS2) < Turret.HARD_STOP_DEG);
            assertTrue("at " + -a, a + lo * runS + lo * lo / (2.0 * t.brakeDegPerS2) < Turret.HARD_STOP_DEG);
        }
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

    /** A velocity servo with a 30 ms lag: the turret stays on a target that turns at 100 deg/s. */
    @Test
    public void theTurretKeepsUpWithATurningRobot() {
        Turret t = new Turret(null);
        t.kP = 12.0 * org.firstinspires.ftc.teamcode.config.QbTuning.Turret.KP;
        t.kV = org.firstinspires.ftc.teamcode.config.QbTuning.Turret.KV_V_PER_DEG_S;
        double angle = -60.0;
        double speed = 0.0;
        for (int k = 0; k < 50; k++) {
            double goal = -60.0 + 100.0 * 0.02 * k;
            t.track(Math.toRadians(goal), 0.0, Math.toRadians(-100.0));
            double p = t.update(raw(angle), 0.0, speed * Turret.COUNTS_PER_DEG, true, 12.0, 0.02);
            speed += (p * Turret.TOP_DEG_PER_S - speed) * 0.02 / 0.05;
            angle += speed * 0.02;
            if (k > 25) {
                assertEquals(goal, angle, 5.0);
            }
        }
    }
}
