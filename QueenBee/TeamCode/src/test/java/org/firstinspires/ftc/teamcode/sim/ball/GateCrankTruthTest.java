package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The crank's angle, one opening per turn, dead zone, spreads, stuck fault, and out-of-phase start [est]. */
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

    private static GateCrankTruth servo() {
        GateCrankTruth g = new GateCrankTruth(3L, false);
        g.command(0.0);
        return g;
    }

    @Test
    public void aPositionalServoOpensAndComesBackTheSameWay() {
        GateCrankTruth g = servo();
        g.command(180.0);
        run(g, 0.0, 0.5 * GateCrankTruth.HALF_TURN_S);
        assertEquals(90.0, StrictMath.toDegrees(g.angleRad), 3.0);
        g.command(Double.NaN);                           // keeps the last one
        run(g, 0.0, GateCrankTruth.HALF_TURN_S);
        assertEquals(180.0, StrictMath.toDegrees(g.angleRad), 1e-6);
        assertEquals(0, g.turns);
        g.speedScale = 0.7;
        g.command(0.0);
        run(g, 0.0, 0.5 * GateCrankTruth.HALF_TURN_S);
        assertEquals(117.0, StrictMath.toDegrees(g.angleRad), 3.0);
        run(g, 0.0, GateCrankTruth.HALF_TURN_S);
        assertEquals(0.0, g.angleRad, 1e-6);
        assertEquals(1, g.openings);
        assertEquals(1, g.turns);
    }

    @Test
    public void aBallHoldsTheFingerUntilItIsGone() {
        GateCrankTruth g = servo();
        g.startPhaseDeg(180.0);
        g.ballAtX = -0.08;
        run(g, 0.0, 0.3);
        assertTrue(g.heldByBall);
        assertTrue(g.tipX() >= -0.08);
        assertTrue(g.longestStallS > 0.1);
        g.ballAtX = Double.NEGATIVE_INFINITY;
        run(g, 0.0, 0.3);
        assertFalse(g.heldByBall);
        assertEquals(0.0, g.angleRad, 1e-6);
    }

    @Test
    public void theFingersForceIsTheTorqueOverTheCranksArm() {
        GateCrankTruth g = servo();
        g.startPhaseDeg(90.0);
        assertEquals(11.9, g.fingerN(), 0.1);
        g.startPhaseDeg(30.0);
        assertEquals(23.8, g.fingerN(), 0.2);
        g.noPower = true;
        assertEquals(0.0, g.fingerN(), 0.0);
    }

    @Test
    public void thePositionalFaults() {
        GateCrankTruth g = servo();
        g.hornOffsetDeg = 20.0;
        run(g, 0.0, 0.3);
        assertEquals(20.0, StrictMath.toDegrees(g.angleRad), 1e-6);
        g.stuck = true;
        g.command(180.0);
        run(g, 0.0, 0.3);
        assertEquals(20.0, StrictMath.toDegrees(g.angleRad), 1e-6);
        g = servo();
        g.continuousMode = true;
        g.command(90.0);
        run(g, 0.0, 0.3);
        assertEquals("the middle stops it", 0.0, g.angleRad, 1e-9);
        g.command(180.0);
        run(g, 0.0, 2.0);
        assertTrue("open never stops turning", g.turns >= 2);
    }

    @Test
    public void withoutPowerABallPushesAPartOpenFingerAwayButNotAClosedOne() {
        double r = 0.5 * org.firstinspires.ftc.teamcode.config.generated.FieldConfig.PIECE_POLLEN_DIAMETER_M;
        GateCrankTruth g = servo();
        g.noPower = true;
        g.pushedOpenBy(r, -0.5 * r, 0.51);
        assertEquals(0.0, g.angleRad, 0.0);
        g.startPhaseDeg(80.0);
        double off = IndexerPath.fingerStandoff(r, g.tipX());
        g.pushedOpenBy(r, -0.5 * off, 0.51);
        assertTrue(StrictMath.toDegrees(g.angleRad) > 80.0);
        assertEquals(0.5 * off, IndexerPath.fingerStandoff(r, g.tipX()), 1e-6);
    }
}
