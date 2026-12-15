package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@code GateCrankTruthTest} (M5-PLAN.md 1.1 SIM; ARCHITECTURE.md 10.3; TEST-PLAN.md 6.3 and 6.7): the continuous
 * crank's true angle, one opening per turn, the dead zone, the per-seed and per-turn spreads, the stuck-crank fault, and
 * an out-of-phase start. The rates are estimates until the gate bench test (M9) [est].
 */
public class GateCrankTruthTest {
    private static final double H = 0.002;

    private static void run(GateCrankTruth g, double power, double seconds) {
        int n = (int) Math.round(seconds / H);
        for (int i = 0; i < n; i++) {
            g.step(power, H);
        }
    }

    @Test
    public void aFullCommandTurnsOnceInTheNominalTimeWithOneOpening() {
        GateCrankTruth g = new GateCrankTruth(3L, false);
        assertFalse("closed at phase 0", g.open());
        double turnS = 2.0 * StrictMath.PI / GateCrankTruth.FULL_RATE_RAD_PER_S;
        run(g, 1.0, turnS + 0.01);
        assertEquals(1, g.turns);
        assertEquals(1, g.openings);
        assertFalse("a full turn ends closed", g.open());
    }

    @Test
    public void theFingerIsClearOnlyBetweenTheReleaseAngleAndItsMirror() {
        GateCrankTruth g = new GateCrankTruth(3L, false);
        double rel = GateCrankTruth.RELEASE_NOMINAL_DEG;
        g.startPhaseDeg(rel - 1.0);
        assertFalse(g.open());
        g.startPhaseDeg(rel + 1.0);
        assertTrue(g.open());
        g.startPhaseDeg(360.0 - rel - 1.0);
        assertTrue(g.open());
        g.startPhaseDeg(360.0 - rel + 1.0);
        assertFalse(g.open());
        g.startPhaseDeg(-30.0);
        assertEquals(330.0, StrictMath.toDegrees(g.phaseRad()), 1e-9);
        assertEquals("finger travel peaks at half a turn", 2.0 * 0.01, travelAt(g, 180.0, 0.01), 1e-12);
    }

    private static double travelAt(GateCrankTruth g, double deg, double radiusM) {
        g.startPhaseDeg(deg);
        return g.fingerTravelM(radiusM);
    }

    @Test
    public void theDeadZoneHoldsTheCrankAndReverseTurnsItBack() {
        GateCrankTruth g = new GateCrankTruth(3L, false);
        run(g, 0.5 * GateCrankTruth.DEAD_ZONE, 1.0);
        assertEquals(0.0, g.angleRad, 0.0);
        run(g, -1.0, 0.1);
        assertTrue(g.angleRad < 0.0);
        assertEquals("a reverse turn does not count forward", 0, g.turns);
    }

    @Test
    public void aStuckCrankNeverTurnsWhateverTheCommand() {
        GateCrankTruth g = new GateCrankTruth(3L, true);
        g.stuck = true;
        run(g, 1.0, 2.0);
        assertEquals(0.0, g.angleRad, 0.0);
        assertEquals(0, g.turns);
        assertEquals(0, g.openings);
        g.stuck = false;
        run(g, 1.0, 1.0);
        assertTrue("freed, it turns again", g.turns >= 2);
    }

    @Test
    public void spreadsStayInsideTheirBoundsAndRepeatForASeed() {
        for (long seed = 1; seed <= 200; seed++) {
            GateCrankTruth g = new GateCrankTruth(seed, true);
            assertTrue(Math.abs(g.seedRateFactor - 1.0) < 5.0 * GateCrankTruth.RATE_SIGMA);
            double rel = StrictMath.toDegrees(g.releaseRad);
            assertTrue(Math.abs(rel - GateCrankTruth.RELEASE_NOMINAL_DEG) <= GateCrankTruth.RELEASE_SPREAD_DEG);
            double rate = g.rateAt(1.0) / GateCrankTruth.FULL_RATE_RAD_PER_S / g.seedRateFactor;
            assertTrue("per-turn spread", Math.abs(rate - 1.0) <= GateCrankTruth.TURN_SPREAD + 1e-12);
        }
        GateCrankTruth a = new GateCrankTruth(77L, true);
        GateCrankTruth b = new GateCrankTruth(77L, true);
        run(a, 0.8, 3.0);
        run(b, 0.8, 3.0);
        assertEquals(a.angleRad, b.angleRad, 0.0);
        assertEquals(a.turns, b.turns);
    }

    @Test
    public void anOutOfPhaseStartOpensEarlyOnTheFirstTurn() {
        GateCrankTruth g = new GateCrankTruth(3L, false);
        g.startPhaseDeg(GateCrankTruth.RELEASE_NOMINAL_DEG - 5.0);
        double fiveDegS = StrictMath.toRadians(6.0) / GateCrankTruth.FULL_RATE_RAD_PER_S;
        run(g, 1.0, fiveDegS);
        assertTrue("open after about 5 deg, not a full turn", g.open());
        assertEquals(1, g.openings);
    }
}
