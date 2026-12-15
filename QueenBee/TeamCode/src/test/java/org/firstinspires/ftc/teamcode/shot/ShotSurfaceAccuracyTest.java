package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Random;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 8.4 (the one surface gate): on 1,000 seeded (R, dz, thetaG) points inside the grid and
 * inside the descent window (DESCENT_MIN to DESCENT_MAX), a direct RK4 run at the check's 5 ms step, flown at the
 * looked-up speed with the surface's spin, passes the aim range within 2 mm vertically at p99 and 5 mm at the worst
 * point. The lob grid separately, inside the lob's descent floor.
 */
public class ShotSurfaceAccuracyTest {
    private static final int POINTS = 1000;

    private static double[] errors(ShotSurface s, double descentMin, double descentMax, int points, long seed) {
        SurfaceGrid g = s.grid();
        Random rnd = new Random(seed);
        SurfaceSample out = new SurfaceSample();
        double[] err = new double[points];
        int n = 0;
        int tries = 0;
        while (n < points) {
            tries++;
            assertTrue("too few feasible points: " + n + " of " + tries, tries < 200 * points);
            double r = g.rStartM + (g.rEndM() - g.rStartM) * rnd.nextDouble();
            double dz = g.dzStartM + (g.dzEndM() - g.dzStartM) * rnd.nextDouble();
            double th = g.thetaStartRad + (g.thetaEndRad() - g.thetaStartRad) * rnd.nextDouble();
            if (!s.lookup(r, dz, th, out)) {
                continue;
            }
            if (out.descentRad < descentMin || out.descentRad > descentMax) {
                continue;
            }
            double z = ShotFixtures.heightAtRange(s, th, out.vgMps, r, ShotFixtures.CHECK_STEP_S);
            err[n++] = Math.abs(z - dz);
        }
        Arrays.sort(err);
        return err;
    }

    private static void gate(String what, double[] err) {
        double p99 = err[(int) Math.ceil(0.99 * err.length) - 1];
        double max = err[err.length - 1];
        System.out.println(what + ": p99 " + p99 * 1000 + " mm, max " + max * 1000 + " mm over " + err.length);
        assertTrue(what + " p99 " + p99 * 1000 + " mm", p99 <= 0.002);
        assertTrue(what + " max " + max * 1000 + " mm", max <= 0.005);
    }

    @Test
    public void hiveSurfacesMeetTheGate() {
        ShotParams p = ShotFixtures.params();
        gate("POLLEN", errors(ShotFixtures.hive(ShotParams.POLLEN), p.descentMinRad, p.descentMaxRad, POINTS, 84));
        gate("NECTAR", errors(ShotFixtures.hive(ShotParams.NECTAR), p.descentMinRad, p.descentMaxRad, POINTS, 85));
    }

    @Test
    public void lobSurfaceMeetsTheGate() {
        ShotParams p = ShotFixtures.params();
        gate("lob", errors(ShotFixtures.lob(), p.lobDescentMinRad, Math.PI / 2, 300, 86));
    }
}
