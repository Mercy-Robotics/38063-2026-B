package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.sim.shot.TruthLaunch;
import org.junit.Test;

/**
 * Energy bounds of the ideal launch: a ball fed from rest gains at most half the energy the wheels lose, a fed ball at
 * most all of it.
 */
public class LaunchEnergyPropertyTest {
    private static double ratio(BallSpec b, double w, double feed, double iw, double g) {
        double[] out = new double[3];
        TruthLaunch.ideal449(w, feed, 0.0, b.massKg, b.radiusM, b.inertiaFactor, 0.036, 0.024, g, iw, out);
        double v = out[1];
        double gained = 0.5 * b.massKg * (v * v - feed * feed) + 0.5 * b.inertiaKgM2() * out[2] * out[2];
        double lost = 0.5 * iw * (w * w - out[0] * out[0]);
        return gained / lost;
    }

    @Test
    public void capturedEnergyIsBounded() {
        Random rnd = new Random(449);
        double worstRest = 0;
        double worstFed = 0;
        for (int i = 0; i < 1000; i++) {
            boolean nectar = rnd.nextBoolean();
            double d = nectar ? 0.0914 : 0.0711;
            double m = (nectar ? 0.043 : 0.025) * (0.9 + 0.2 * rnd.nextDouble());
            BallSpec b = new BallSpec(nectar ? BallType.OWN_NECTAR : BallType.POLLEN, d * (0.97 + 0.06 * rnd.nextDouble()),
                    m, 0.6 + 0.067 * rnd.nextDouble(), 0.5, 0, 0, 0, 0);
            double w = (800 + 2700 * rnd.nextDouble()) * 2 * Math.PI / 60;
            double iw = 2.0e-4 + 3.0e-4 * rnd.nextDouble();
            double g = 1.1 + 0.4 * rnd.nextDouble();
            double rest = ratio(b, w, 0.0, iw, g);
            worstRest = Math.max(worstRest, rest);
            assertTrue("case " + i + " from rest " + rest, rest > 0 && rest <= 0.5 + 1e-12);
            // slower than the pinch surface, as on the robot
            double feed = (0.2 + 0.4 * rnd.nextDouble()) * w * 0.036;
            double fed = ratio(b, w, feed, iw, g);
            worstFed = Math.max(worstFed, fed);
            assertTrue("case " + i + " fed " + fed, fed > 0 && fed <= 1.0 + 1e-12);
        }
        assertTrue(worstRest > 0.4);
        assertTrue(worstFed > 0.6);
    }

    @Test
    public void fixtureRatiosSitInTheirBand() {
        double w = 2454 * 2 * Math.PI / 60;
        double p = ratio(ShotFixtures.pollen(), w, 3.9, 3.05e-4, 1.35);
        double n = ratio(ShotFixtures.nectar(), w, 3.9, 3.05e-4, 1.35);
        assertTrue("POLLEN fed " + p, p >= 0.69 && p <= 0.72);
        assertTrue("NECTAR fed " + n, n >= 0.69 && n <= 0.72);
        assertTrue(ratio(ShotFixtures.pollen(), w, 0.0, 3.05e-4, 1.35) < 0.5);
        assertTrue(ratio(ShotFixtures.nectar(), w, 0.0, 3.05e-4, 1.35) < 0.5);
    }
}
