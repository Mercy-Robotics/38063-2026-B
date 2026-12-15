package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.junit.Test;

/**
 * M4 plan 1.1 ({@code ShotSurfaceHashTest}; SHOT-PHYSICS.md 8.3, ARCHITECTURE.md 9.3): the header stores every input
 * value and their SHA-256 {@code inputHash}; the solver uses the stored values, not the live ones; a mismatch at INIT
 * posts a rebuild in practice and, under {@code MATCH_LOCK}, raises the WARNING "Saved shot tuning not applied: write it
 * to code or clear it", uses the committed surface, and leaves scoring on (never FATAL).
 */
public class ShotSurfaceHashTest {
    /** A surface saved with tuning that differs from the committed values: Cd 0.45, clScale 0.5, decay 20 s, 1,600 m. */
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
        // every block value is part of the hash: changing any one changes it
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
        BallSpec live = ShotFixtures.pollen(); // the committed Cd 0.50, clScale 0, no decay
        AirSpec liveAir = ShotFixtures.air(); // sea level
        ShotSurface loaded = loader.load(new ByteArrayInputStream(ShotSurfaceFile.toBytes(s)), live, liveAir);
        assertNotNull(loader.lastError(), loaded);
        assertFalse("Robot Check: the event air differs from the surface's", loader.lastAirMatches());
        assertEquals(0.45, loaded.ball().cd, 0.0);
        assertEquals(0.5, loaded.ball().clScale, 0.0);
        assertEquals(20.0, loaded.ball().spinDecayTauS, 0.0);
        assertEquals(s.air().rhoKgM3, loaded.air().rhoKgM3, 0.0);
        assertEquals(9.80, loaded.air().gMps2, 0.0);
        assertEquals(s.spinRatio(), loaded.spinRatio(), 0.0);
        assertEquals(0.004, loaded.stepS(), 0.0);
        assertEquals("the type and the spreads come from the live ball", live.type, loaded.ball().type);
        assertEquals(live.inertiaFactor, loaded.ball().inertiaFactor, 0.0);
        // a check flown with the surface's own ball and air agrees with the surface (the same coefficients)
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
        // and the live values do not match the surface
        int t = ShotSurfaceLoader.triggers(loaded, live, liveAir, ShotFixtures.spinRatio(ShotParams.POLLEN));
        assertEquals(ShotSurfaceLoader.T_CD | ShotSurfaceLoader.T_CL_SCALE | ShotSurfaceLoader.T_SPIN_DECAY
                | ShotSurfaceLoader.T_AIR | ShotSurfaceLoader.T_SPIN_RATIO, t);
        assertFalse(ShotSurfaceLoader.matches(loaded, live, liveAir, ShotFixtures.spinRatio(ShotParams.POLLEN)));
        assertTrue(ShotSurfaceLoader.matches(loaded, loaded.ball(), loaded.air(), loaded.spinRatio()));
        assertTrue(ShotSurfaceLoader.hashMatches(loaded, s.inputBlock()));
        assertFalse(ShotSurfaceLoader.hashMatches(loaded, ShotSurface.inputBlock(ShotParams.POLLEN, live, liveAir,
                loaded.spinRatio(), 0.004, loaded.grid())));
    }

    private static double heightWithLive(BallSpec b, AirSpec a, double spin, double theta, double v, double r) {
        ShotSurface tmp = new ShotSurface(ShotParams.POLLEN, ShotFixtures.coarseGrid(), b, a, spin, 0.004,
                new float[ShotFixtures.coarseGrid().cells() * ShotSurface.FIELDS]);
        return ShotFixtures.heightAtRange(tmp, theta, v, r, 0.004);
    }

    /** The committed (asset) surface loaded at INIT while the saved tuning differs (Cd 0.45 live). */
    private static ShotSurfaceRebuild initWithMismatch(boolean matchLock, Alerts alerts, ComputeWorker worker)
            throws IOException {
        ShotSurfaceLoader loader = new ShotSurfaceLoader(alerts);
        ShotSurfaceRebuild r = new ShotSurfaceRebuild(alerts, worker, matchLock, ShotFixtures.BUILD_STEP_S, null);
        ShotSurface asset = ShotSurfaceRebuildTest.committed()[ShotSurfaceRebuild.SLOT_POLLEN];
        r.setCommitted(ShotSurfaceRebuild.SLOT_POLLEN, loader.load(new ByteArrayInputStream(
                ShotSurfaceFile.toBytes(asset)), ShotFixtures.pollen(), ShotFixtures.air()));
        for (int s = 1; s < ShotSurfaceRebuild.SLOTS; s++) {
            r.setCommitted(s, ShotSurfaceRebuildTest.committed()[s]);
        }
        ShotSurfaceRebuild.Live live = ShotSurfaceRebuildTest.committedLive();
        live.set(ShotParams.POLLEN, ShotFixtures.pollen().withAero(0.45, 0.0), ShotFixtures.spinRatio(ShotParams.POLLEN));
        r.step(false, true, live, new WorkerInputs()); // the first INIT loop
        return r;
    }

    @Test
    public void anInitMismatchPostsARebuildInPractice() throws IOException {
        Alerts alerts = new Alerts();
        ComputeWorker worker = ComputeWorker.inline(new TestClock());
        ShotSurfaceRebuild r = initWithMismatch(false, alerts, worker);
        assertEquals(1, r.postCount());
        assertTrue(worker.pending(ComputeWorker.Priority.REBUILD));
        assertTrue(r.rebuilding());
        assertFalse(r.notApplied());
        assertNotNull("the committed surface is in use meanwhile", r.surface(ShotSurfaceRebuild.SLOT_POLLEN));
        assertEquals(0.50, r.surface(ShotSurfaceRebuild.SLOT_POLLEN).ball().cd, 0.0);
    }

    @Test
    public void theCommittedAirMatchesTheCommittedEventAir() throws IOException {
        ShotSurfaceLoader loader = new ShotSurfaceLoader(new Alerts());
        ShotSurface asset = ShotSurfaceRebuildTest.committed()[ShotSurfaceRebuild.SLOT_NECTAR];
        assertNotNull(loader.load(new ByteArrayInputStream(ShotSurfaceFile.toBytes(asset)), ShotFixtures.nectar(),
                ShotFixtures.air()));
        assertTrue(loader.lastAirMatches());
    }

    @Test
    public void underMatchLockAMismatchIsAWarningWithTheCommittedSurfaceAndScoringOn() throws IOException {
        Alerts alerts = new Alerts();
        ComputeWorker worker = ComputeWorker.inline(new TestClock());
        ShotSurfaceRebuild r = initWithMismatch(true, alerts, worker);
        assertEquals("never a rebuild", 0, r.postCount());
        assertFalse(worker.busy());
        int id = alerts.find(ShotSurfaceRebuild.NOT_APPLIED);
        assertTrue(alerts.isActive(id));
        assertEquals(Alerts.Level.WARNING, alerts.level(id));
        assertEquals("Saved shot tuning not applied: write it to code or clear it", alerts.detail(id));
        assertEquals("never FATAL", Alerts.Level.WARNING, alerts.highestActive());
        ShotSurface used = r.surface(ShotSurfaceRebuild.SLOT_POLLEN);
        assertNotNull("the committed surface is used", used);
        assertEquals(0.50, used.ball().cd, 0.0);
        assertSame(used, r.committed(ShotSurfaceRebuild.SLOT_POLLEN));
        assertFalse("scoring stays on: SURFACE_REBUILDING is not raised", r.rebuilding());
    }
}
