package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 8.1, 8.2, 8.4: the one grid; the needed speed rises with range; feasible cells cover
 * 1.0 to 3.5 m with the lift down and raised for both pieces; NaN outside the descending branch and no extrapolation;
 * a deterministic build, and a chunked build cancelled between rows gives the same {@code contentCrc}.
 */
public class ShotSurfaceShapeTest {
    private static final double DEG = Math.PI / 180;

    @Test
    public void theOneGrid() {
        SurfaceGrid g = SurfaceGrid.hive();
        assertEquals(77, g.rCount);
        assertEquals(11, g.dzCount);
        assertEquals(71, g.thetaCount);
        assertEquals(451, g.vCount);
        assertEquals(60137, g.cells());
        assertEquals(0.60, g.rStartM, 0.0);
        assertEquals(4.40, g.rEndM(), 1e-12);
        assertEquals(0.70, g.dzStartM, 0.0);
        assertEquals(1.20, g.dzEndM(), 1e-12);
        assertEquals(15 * DEG, g.thetaStartRad, 1e-15);
        assertEquals(85 * DEG, g.thetaEndRad(), 1e-12);
        assertEquals(11.0, g.v(g.vCount - 1), 1e-12);
        // 1.44 MB per piece (24 bytes a cell)
        assertEquals(1443288, g.cells() * ShotSurface.FIELDS * 4);
        SurfaceGrid lob = SurfaceGrid.lob();
        assertEquals(600, lob.cells()); // R by 25 mm (14 KB): 50 mm missed the 2 mm gate (p99 2.1 mm)
        assertEquals(73 * DEG, lob.thetaStartRad, 1e-15);
        assertEquals(82 * DEG, lob.thetaEndRad(), 1e-12);
        assertEquals(0.25, lob.rStartM, 0.0);
        assertEquals(0.60, lob.rEndM(), 1e-12);
        assertEquals(-0.10, lob.dzStartM, 0.0);
        assertEquals(0.20, lob.dzEndM(), 1e-12);
        assertTrue(SurfaceGrid.fromBlock(blockOf(g), 0).sameAs(g));
    }

    private static double[] blockOf(SurfaceGrid g) {
        double[] b = new double[12];
        g.toBlock(b, 0);
        return b;
    }

    @Test
    public void speedRisesWithRangeAndCellsDescend() {
        for (int piece = 0; piece < 2; piece++) {
            ShotSurface s = ShotFixtures.hive(piece);
            SurfaceGrid g = s.grid();
            int feasible = 0;
            for (int it = 0; it < g.thetaCount; it++) {
                for (int j = 0; j < g.dzCount; j++) {
                    double last = Double.NaN;
                    for (int ir = 0; ir < g.rCount; ir++) {
                        float v = s.cell(it, j, ir, ShotSurface.F_VG);
                        if (v != v) {
                            continue;
                        }
                        feasible++;
                        assertTrue("descending at " + it + "," + j + "," + ir, s.cell(it, j, ir, ShotSurface.F_DESCENT) > 0);
                        assertTrue(s.cell(it, j, ir, ShotSurface.F_TOF) > 0);
                        assertTrue(s.cell(it, j, ir, ShotSurface.F_ARRIVE) > 0);
                        assertTrue(s.cell(it, j, ir, ShotSurface.F_DZDV) > 0);
                        if (last == last) {
                            assertTrue("speed rises with range at " + it + "," + j + "," + ir, v > last);
                        }
                        last = v;
                    }
                }
            }
            assertEquals(feasible, s.feasibleCells());
            assertTrue(feasible > g.cells() / 3);
            assertTrue("some cells are out of reach", feasible < g.cells());
        }
    }

    @Test
    public void feasibleOverTheShootingRangeLiftDownAndRaised() {
        ShotParams p = ShotFixtures.params();
        SurfaceSample out = new SurfaceSample();
        double aim = FieldConfig.HIVE_AIM_Z_M;
        for (int piece = 0; piece < 2; piece++) {
            ShotSurface s = ShotFixtures.hive(piece);
            double releaseDown = ReleaseGeometry.releaseZM(piece, 55 * DEG);
            for (double lift : new double[]{0.0, QbConfig.Lift.TRAVEL_M}) {
                double dz = aim - (releaseDown + lift);
                assertTrue("dz " + dz + " inside the grid", dz >= 0.70 && dz <= 1.20);
                for (double r = 1.0; r <= 3.5 + 1e-9; r += 0.1) {
                    boolean any = false;
                    for (double th = 15; th <= 85; th += 0.5) {
                        if (s.lookup(r, dz, th * DEG, out) && out.descentRad >= p.descentMinRad
                                && out.descentRad <= p.descentMaxRad) {
                            any = true;
                            break;
                        }
                    }
                    assertTrue("piece " + piece + " lift " + lift + " R " + r, any);
                }
            }
        }
    }

    @Test
    public void noAnswerOutsideTheGridOrTheDescendingBranch() {
        ShotSurface s = ShotFixtures.coarse(ShotParams.POLLEN);
        SurfaceSample out = new SurfaceSample();
        assertTrue(s.lookup(2.0, 0.95, 55 * DEG, out));
        assertFalse(s.lookup(0.59, 0.95, 55 * DEG, out));
        assertEquals(NoShotReason.OUT_OF_RANGE_NEAR, out.reason);
        assertFalse(s.lookup(4.41, 0.95, 55 * DEG, out));
        assertEquals(NoShotReason.OUT_OF_RANGE_FAR, out.reason);
        assertFalse(s.lookup(2.0, 0.69, 55 * DEG, out));
        assertEquals(NoShotReason.OUT_OF_SURFACE, out.reason);
        assertFalse(s.lookup(2.0, 1.21, 55 * DEG, out));
        assertFalse(s.lookup(2.0, 0.95, 14 * DEG, out));
        assertFalse(s.lookup(2.0, 0.95, 86 * DEG, out));
        assertFalse(s.lookup(Double.NaN, 0.95, 55 * DEG, out));
        assertTrue(Double.isNaN(out.vgMps));
        // 15 deg cannot reach 1.2 m on the way down at 0.6 m (it would need far more than 11 m/s)
        assertFalse(s.lookup(0.6, 1.2, 15 * DEG, out));
        assertEquals(NoShotReason.OUT_OF_SURFACE, out.reason);
        // prepare once, read many elevations
        SurfaceSample cur = new SurfaceSample();
        s.prepare(2.0, 0.95, cur);
        assertTrue(cur.preparedOk());
        assertTrue(s.lookup(cur, 55 * DEG));
        SurfaceSample one = new SurfaceSample();
        s.lookup(2.0, 0.95, 55 * DEG, one);
        assertEquals(one.vgMps, cur.vgMps, 0.0);
        // on a grid node with feasible neighbors the read returns the stored value
        int[] node = feasibleNode(s);
        assertTrue(s.lookup(s.grid().r(node[2]), s.grid().dz(node[1]), s.grid().theta(node[0]), out));
        assertEquals(s.cell(node[0], node[1], node[2], ShotSurface.F_VG), out.vgMps, 1e-5);
        assertEquals(s.cell(node[0], node[1], node[2], ShotSurface.F_TOF), out.tofS, 1e-6);
    }

    /** A node (theta, dz, R) away from the grid edges whose 3 x 3 x 3 neighborhood is all feasible. */
    private static int[] feasibleNode(ShotSurface s) {
        SurfaceGrid g = s.grid();
        for (int it = 2; it < g.thetaCount - 2; it++) {
            for (int j = 1; j < g.dzCount - 1; j++) {
                for (int ir = 1; ir < g.rCount - 1; ir++) {
                    boolean ok = true;
                    for (int a = -1; a <= 1 && ok; a++) {
                        for (int b = -1; b <= 1 && ok; b++) {
                            for (int c = -1; c <= 1 && ok; c++) {
                                float v = s.cell(it + a, j + b, ir + c, ShotSurface.F_VG);
                                ok = v == v;
                            }
                        }
                    }
                    if (ok) {
                        return new int[]{it, j, ir};
                    }
                }
            }
        }
        throw new AssertionError("no feasible node");
    }

    @Test
    public void deterministicAndChunkedBuildsMatch() {
        ShotSurface straight = ShotFixtures.coarse(ShotParams.NECTAR);
        ShotSurface again = ShotFixtures.build(ShotParams.NECTAR, ShotFixtures.coarseGrid());
        assertEquals(straight.contentCrc(), again.contentCrc());
        assertEquals(straight.inputHash(), again.inputHash());
        ShotSurfaceBuilder b = new ShotSurfaceBuilder(ShotParams.NECTAR, ShotFixtures.nectar(), ShotFixtures.air(),
                ShotFixtures.spinRatio(ShotParams.NECTAR), ShotFixtures.coarseGrid(), ShotFixtures.BUILD_STEP_S);
        assertEquals(3, b.runRows(3));
        b.cancel();
        assertEquals(0, b.runRows(5));
        assertEquals(3, b.rowsDone());
        assertFalse(b.done());
        try {
            b.finish();
            assertTrue("finish before the last row must throw", false);
        } catch (IllegalStateException expected) {
            // the build is not done
        }
        b.resume();
        b.runRows(4);
        b.runRows(Integer.MAX_VALUE);
        assertTrue(b.done());
        ShotSurface chunked = b.finish();
        assertEquals(straight.contentCrc(), chunked.contentCrc());
        assertEquals(straight.inputHash(), chunked.inputHash());
        // an input change changes the hash
        ShotSurface otherCd = ShotSurfaceBuilder.build(ShotParams.NECTAR, ShotFixtures.nectar().withAero(0.45, 0.0),
                ShotFixtures.air(), ShotFixtures.spinRatio(ShotParams.NECTAR), ShotFixtures.coarseGrid(),
                ShotFixtures.BUILD_STEP_S);
        assertNotEquals(straight.inputHash(), otherCd.inputHash());
        assertNotEquals(straight.contentCrc(), otherCd.contentCrc());
        // the block holds the inputs
        double[] block = straight.inputBlock();
        assertEquals(ShotSurface.BLOCK_SIZE, block.length);
        assertEquals(ShotFixtures.nectar().cd, block[ShotSurface.B_CD], 0.0);
        assertEquals(ShotFixtures.BUILD_STEP_S, block[ShotSurface.B_STEP], 0.0);
        assertEquals(32, straight.inputHashBytes().length);
    }
}
