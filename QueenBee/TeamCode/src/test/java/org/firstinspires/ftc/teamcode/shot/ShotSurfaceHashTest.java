package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.junit.Test;

public class ShotSurfaceHashTest {
    /** Built with values that differ from the committed ones. */
    private static ShotSurface saved;

    private static synchronized ShotSurface saved() {
        if (saved == null) {
            BallSpec b = ShotFixtures.pollen().withAero(0.45, 0.5).withSpinDecay(20.0);
            saved = ShotSurfaceBuilder.build(ShotParams.POLLEN, b, AirSpec.fromEvent(1600.0, 25.0, 9.80),
                    ShotFixtures.spinRatio(ShotParams.POLLEN) + 0.01, ShotFixtures.coarseGrid(), 0.004);
        }
        return saved;
    }

    private static ShotSurfaceFile.Contents contents(ShotSurface s) throws IOException {
        return ShotSurfaceFile.read(new ByteArrayInputStream(ShotSurfaceFile.toBytes(s)));
    }

    @Test
    public void theHeaderStoresEveryInputValueAndTheirHash() throws IOException {
        ShotSurface s = saved();
        ShotSurfaceFile.Contents c = contents(s);
        double[] b = c.block;
        assertEquals(ShotSurface.BLOCK_SIZE, b.length);
        assertEquals(ShotSurface.BLOCK_VERSION, b[ShotSurface.B_VERSION], 0.0);
        assertEquals(ShotParams.POLLEN, b[ShotSurface.B_PIECE], 0.0);
        assertEquals(s.ball().diameterM, b[ShotSurface.B_DIAMETER], 0.0);
        assertEquals(s.ball().massKg, b[ShotSurface.B_MASS], 0.0);
        assertEquals(0.45, b[ShotSurface.B_CD], 0.0);
        assertEquals(0.5, b[ShotSurface.B_CL_SCALE], 0.0);
        assertEquals(20.0, b[ShotSurface.B_SPIN_DECAY], 0.0);
        assertEquals(s.air().rhoKgM3, b[ShotSurface.B_RHO], 0.0);
        assertEquals(9.80, b[ShotSurface.B_G], 0.0);
        assertEquals(s.spinRatio(), b[ShotSurface.B_SPIN_RATIO], 0.0);
        assertEquals(0.004, b[ShotSurface.B_STEP], 0.0);
        assertTrue(SurfaceGrid.fromBlock(b, ShotSurface.B_GRID).sameAs(ShotFixtures.coarseGrid()));
        assertArrayEquals("the stored hash is the SHA-256 of the stored block", ShotSurface.sha256(b), c.inputHash);
        assertArrayEquals(s.inputHashBytes(), c.inputHash);
        for (int i = 0; i < b.length; i++) {
            double[] other = b.clone();
            other[i] = other[i] + 1.0;
            assertFalse("block value " + i + " is hashed", Arrays.equals(c.inputHash, ShotSurface.sha256(other)));
        }
    }

    @Test
    public void theSolverUsesTheStoredValuesNotTheLiveOnes() throws IOException {
        ShotSurface s = saved();
        ShotSurfaceLoader loader = new ShotSurfaceLoader(new Alerts());
        BallSpec live = ShotFixtures.pollen();
        AirSpec liveAir = ShotFixtures.air(); // sea level
        ShotSurface loaded = loader.load(new ByteArrayInputStream(ShotSurfaceFile.toBytes(s)), live, liveAir, "test.bin");
        assertNotNull(loaded);
        assertEquals(0.45, loaded.ball().cd, 0.0);
        assertEquals(0.5, loaded.ball().clScale, 0.0);
        assertEquals(20.0, loaded.ball().spinDecayTauS, 0.0);
        assertEquals(s.air().rhoKgM3, loaded.air().rhoKgM3, 0.0);
        assertEquals(9.80, loaded.air().gMps2, 0.0);
        assertEquals(s.spinRatio(), loaded.spinRatio(), 0.0);
        assertEquals(0.004, loaded.stepS(), 0.0);
        assertEquals("the type and the spreads come from the live ball", live.type, loaded.ball().type);
        assertEquals(live.inertiaFactor, loaded.ball().inertiaFactor, 0.0);
        // the stored ball and air fly to the stored point; the live ones do not
        SurfaceSample out = new SurfaceSample();
        SurfaceGrid g = ShotFixtures.coarseGrid();
        double dz = g.dz(1);
        double theta = Double.NaN;
        double r = Double.NaN;
        for (int it = 4; it < g.thetaCount - 4 && theta != theta; it++) {
            for (int ir = 4; ir < g.rCount - 2; ir++) {
                // between nodes, so the read interpolates in every axis
                double tt = g.theta(it) + 0.4 * g.thetaStepRad;
                double rr = g.r(ir) + 0.3 * g.rStepM;
                if (loaded.lookup(rr, dz + 0.1 * g.dzStepM, tt, out)) {
                    theta = tt;
                    r = rr;
                    dz += 0.1 * g.dzStepM;
                    break;
                }
            }
        }
        assertTrue("a feasible cell in the middle of the grid", theta == theta);
        double z = ShotFixtures.heightAtRange(loaded, theta, out.vgMps, r, 0.004);
        double zLive = heightWithLive(live, liveAir, loaded.spinRatio(), theta, out.vgMps, r);
        String miss = String.format(java.util.Locale.ROOT, "stored values miss by %.4f m, live values by %.4f m",
                z - dz, zLive - dz);
        assertEquals("the stored values fly to the stored point (coarse grid): " + miss, dz, z, 0.02);
        assertTrue("the live values would miss by much more: " + miss, Math.abs(zLive - dz) > 4 * Math.abs(z - dz));
        double spin = ShotFixtures.spinRatio(ShotParams.POLLEN);
        assertTrue(differ(loaded, live, liveAir, spin));
        assertFalse(differ(loaded, loaded.ball(), loaded.air(), loaded.spinRatio()));
    }

    private static boolean differ(ShotSurface surface, BallSpec ball, AirSpec air, double spinRatio) {
        double[] ref = new double[ShotSurfaceLoader.V_SIZE];
        ShotSurfaceLoader.values(surface, ref);
        return ShotSurfaceLoader.differ(ref, new double[]{ball.diameterM, ball.massKg, ball.cd, ball.clScale,
                ball.spinDecayTauS, air.rhoKgM3, air.gMps2, spinRatio});
    }

    private static double heightWithLive(BallSpec b, AirSpec a, double spin, double theta, double v, double r) {
        ShotSurface tmp = new ShotSurface(ShotParams.POLLEN, ShotFixtures.coarseGrid(), b, a, spin, 0.004,
                new float[ShotFixtures.coarseGrid().cells() * ShotSurface.FIELDS]);
        return ShotFixtures.heightAtRange(tmp, theta, v, r, 0.004);
    }
}
