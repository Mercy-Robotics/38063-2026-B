package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * ShotUncertainty (SHOT-PHYSICS.md 11.2 to 11.4; M4-PLAN.md 1.1): P(make) by 8-point Gauss-Legendre over at most 4
 * pieces agrees with a 200,000-sample Monte Carlo within 0.01 over CELL pentagons (several descents, offsets, and
 * spreads) and the FLOWER window; the sigma budget adds its terms in quadrature.
 */
public class ShotUncertaintyTest {
    private static final double DEG = Math.PI / 180.0;
    private static final int SAMPLES = 200_000;

    /** The Monte Carlo fraction of 2D normal samples (centered at the origin) inside a convex CCW polygon. */
    private static double monteCarlo(double[] u, double[] v, int n, double sigLat, double sigVert, long seed) {
        Random rnd = new Random(seed);
        int in = 0;
        for (int s = 0; s < SAMPLES; s++) {
            double x = rnd.nextGaussian() * sigLat;
            double y = rnd.nextGaussian() * sigVert;
            boolean inside = true;
            for (int i = 0; i < n && inside; i++) {
                int j = (i + 1) % n;
                double ex = u[j] - u[i];
                double ey = v[j] - v[i];
                inside = ex * (y - v[i]) - ey * (x - u[i]) >= 0.0;
            }
            if (inside) {
                in++;
            }
        }
        return in / (double) SAMPLES;
    }

    /** The r_b-shrunk region of a CELL crossing (relative to the crossing point), via the integrator's shrink. */
    private static int shrunkCell(double descentDeg, double hM, double offM, double rb, double[] u, double[] v) {
        HiveModel h = new HiveModel();
        h.assume(TagMap.HIVE_RED, true);
        ShotTarget t = new ShotTarget();
        h.target(Alliance.RED, 0L, t);
        Vec3 p = ApertureCheckTest.column(t, hM);
        p.x += offM;
        ApertureCheck.Result r = new ApertureCheck.Result();
        new ApertureCheck().evaluate(t, ApertureCheckTest.headOn(p, descentDeg * DEG, 4.0), rb, r);
        assertTrue(ShotUncertainty.shrink(r.polyU, r.polyV, r.polyCount, rb, u, v));
        return r.polyCount;
    }

    @Test
    public void cellPentagonAgreesWithMonteCarlo() {
        ShotUncertainty unc = new ShotUncertainty(ShotFixtures.freshParams());
        double rb = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double[][] cases = {
            // descent deg, height up the opening, lateral offset, sigLat, sigVert
            {40, 0.15, 0.00, 0.03, 0.04},
            {25, 0.10, 0.05, 0.05, 0.06},
            {55, 0.20, -0.08, 0.04, 0.03},
            {35, 0.06, 0.10, 0.08, 0.10},
            {60, 0.25, 0.00, 0.12, 0.15},
            {30, 0.15, 0.15, 0.02, 0.02},
        };
        double[] u = new double[ApertureCheck.MAX_PROJECTED];
        double[] v = new double[ApertureCheck.MAX_PROJECTED];
        long seed = 1;
        for (double[] c : cases) {
            int n = shrunkCell(c[0], c[1], c[2], rb, u, v);
            double p = unc.pMakeRegion(u, v, n, c[3], c[4]);
            double mc = monteCarlo(u, v, n, c[3], c[4], seed++);
            assertEquals("case descent " + c[0] + " offset " + c[2], mc, p, 0.01);
        }
    }

    @Test
    public void flowerWindowAgreesWithMonteCarlo() {
        ShotUncertainty unc = new ShotUncertainty(ShotFixtures.freshParams());
        double[] u = {-0.004, 0.006, 0.006, -0.004};
        double[] v = {-0.003, -0.003, 0.005, 0.005};
        double p = unc.pMakeRegion(u, v, 4, 0.004, 0.003);
        assertEquals(monteCarlo(u, v, 4, 0.004, 0.003, 99), p, 0.01);
        // the rectangle form matches the region form
        assertEquals(p, unc.pRect(0.004, 0.006, 0.003, 0.005, 0.004, 0.003), 1e-6);
    }

    @Test
    public void atMostFourPiecesAndTheCallCount() {
        ShotUncertainty unc = new ShotUncertainty(ShotFixtures.freshParams());
        double rb = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double[] u = new double[ApertureCheck.MAX_PROJECTED];
        double[] v = new double[ApertureCheck.MAX_PROJECTED];
        int n = shrunkCell(40, 0.15, 0.0, rb, u, v);
        unc.resetCounts();
        unc.pMakeRegion(u, v, n, 0.03, 0.04);
        assertEquals(1, unc.integrals());
        assertTrue("calls " + unc.transcendentalCalls(), unc.transcendentalCalls() <= 96);
        assertEquals(0, unc.transcendentalCalls() % 3);
    }

    @Test
    public void badSpreadsAndEmptyRegionsAreZero() {
        ShotUncertainty unc = new ShotUncertainty(ShotFixtures.freshParams());
        double[] u = {-0.01, 0.01, 0.01, -0.01};
        double[] v = {-0.01, -0.01, 0.01, 0.01};
        assertEquals(0.0, unc.pMakeRegion(u, v, 4, 0.0, 0.01), 0.0);
        assertEquals(0.0, unc.pMakeRegion(u, v, 4, Double.NaN, 0.01), 0.0);
        assertEquals(0.0, unc.pMakeRegion(u, v, 2, 0.01, 0.01), 0.0);
        // a shrink that swallows the region
        double[] su = new double[4];
        double[] sv = new double[4];
        assertTrue(!ShotUncertainty.shrink(u, v, 4, 0.02, su, sv));
    }

    @Test
    public void budgetAddsInQuadrature() {
        ShotParams p = ShotFixtures.freshParams();
        ShotUncertainty unc = new ShotUncertainty(p);
        ShotInputs in = new ShotInputs();
        ShotUncertainty.Budget b = new ShotUncertainty.Budget();
        // still, no covariance, no drive since the fix: the pose sigma is the fix floor
        unc.budget(in, ShotParams.POLLEN, 0.15, 0.6, 2.0, 1.0, 0.0, Math.cos(40 * DEG), Math.sin(40 * DEG), 6.0, 0.2,
                0.5, 0.0, 0.0, false, 0.0, 0.0, false, b);
        assertEquals(p.sigmaPosFixM, b.sigmaPosParM, 1e-12);
        double tv = 0.6 * p.sigmaVelMps;
        double accA = 0.5 * 0.15 * 0.15 * p.sigmaAccMps2;
        double accB = 0.15 * 0.6 * p.sigmaAccMps2;
        double r = Math.sqrt(p.sigmaPosFixM * p.sigmaPosFixM + tv * tv + accA * accA + accB * accB);
        assertEquals(r, b.sigmaRM, 1e-12);
        double az = Math.sqrt(p.sigmaTurretRad * p.sigmaTurretRad + p.sigmaHeadingRad * p.sigmaHeadingRad);
        assertEquals(az, b.sigmaAzRad, 1e-12);
        double perp = Math.sqrt(r * r + (2.0 * az) * (2.0 * az));
        assertEquals(perp, b.sigmaPerpM, 1e-12);
        assertEquals(Math.sqrt(perp * perp + p.sigmaModelLatM * p.sigmaModelLatM), b.sigmaLatM, 1e-12);
        // the camera vector uses the tag solve's spread
        unc.budget(in, ShotParams.POLLEN, 0.15, 0.6, 2.0, 1.0, 0.0, 0.7, 0.7, 6.0, 0.2, 0.5, 0.0, 0.0, true, 0.0,
                0.0, false, b);
        assertEquals(p.sigmaCamPosM, b.sigmaPosParM, 1e-12);
        // the lob adds the seat spread across the path [VERIFY SHOVEL-v2]
        double lat0 = b.sigmaLatM;
        unc.budget(in, ShotParams.NECTAR, 0.15, 0.6, 2.0, 1.0, 0.0, 0.7, 0.7, 6.0, 0.2, 0.5, 0.0, 0.0, true, 0.0, 0.0,
                true, b);
        assertTrue(b.sigmaLatM > lat0 - 1e-12);
        // the cross-check inflation widens the azimuth
        unc.budget(in, ShotParams.POLLEN, 0.15, 0.6, 2.0, 1.0, 0.0, 0.7, 0.7, 6.0, 0.2, 0.5, 0.0, 0.0, false,
                1.0 * DEG, 0.05, false, b);
        assertTrue(b.sigmaAzRad > az);
    }
}
