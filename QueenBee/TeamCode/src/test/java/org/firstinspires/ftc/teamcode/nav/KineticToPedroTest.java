package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticPathfinder;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.avoid.Detour;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.junit.Test;

/**
 * Kinetic waypoints to the Pedro-free control points of a {@link PathResult} (AUTO-PLANNER.md 10.2): anchors and
 * handles in meters, a live Kinetic path kept within {@link KineticToPedro#SHAPE_TOL_M}, too many anchors approximated
 * to {@link PathResult#MAX_SEGMENTS} with the ends kept, the cached leg as straight cubics, the velocity seed, and the
 * footprint sweep against the grown frame and the walls.
 */
public class KineticToPedroTest {
    static final double M = KineticToPedro.M_PER_IN;

    private static KineticPath.Waypoint wp(double x, double y, double[] prev, double[] next) {
        return new KineticPath.Waypoint(x, y, prev, next, null, false);
    }

    @Test
    public void convertsAnchorsAndHandlesToMeters() {
        List<KineticPath.Waypoint> w = new ArrayList<>();
        w.add(wp(10, 20, null, new double[]{20, 20}));
        w.add(wp(40, 20, new double[]{30, 20}, null));
        PathResult r = new PathResult();
        assertEquals(1, new KineticToPedro().convert(w, r));
        assertTrue(r.valid);
        assertEquals(PathResult.OK, r.reason);
        assertEquals(10 * M, r.pointX[0], 1e-12);
        assertEquals(20 * M, r.pointX[1], 1e-12);
        assertEquals(30 * M, r.pointX[2], 1e-12);
        assertEquals(40 * M, r.pointX[3], 1e-12);
        assertEquals(30 * M, r.lengthM, 1e-9);
        assertEquals(0, new KineticToPedro().convert(w.subList(0, 1), new PathResult()));
    }

    @Test
    public void tooManyAnchorsAreApproximatedWithTheEndsKept() {
        List<KineticPath.Waypoint> w = new ArrayList<>();
        int n = PathResult.MAX_SEGMENTS + 6;
        for (int i = 0; i < n; i++) {
            w.add(wp(10 + 5 * i, 30 + 3 * Math.sin(i), null, null));
        }
        KineticToPedro c = new KineticToPedro();
        PathResult r = new PathResult();
        assertEquals(PathResult.MAX_SEGMENTS, c.convert(w, r));
        assertTrue(c.lastApproximated());
        assertEquals(10 * M, r.pointX[0], 1e-12);
        assertEquals(w.get(n - 1).ax * M, r.pointX[3 * PathResult.MAX_SEGMENTS], 1e-12);
    }

    @Test
    public void aLiveKineticPathKeepsItsShape() {
        PathService svc = new PathService(null);
        PathRequest q = new PathRequest();
        q.startXM = 0.4;
        q.startYM = StaticKeepOuts.HIVE_CY_M;
        q.goalXM = 3.2;
        q.goalYM = StaticKeepOuts.HIVE_CY_M + 0.2;
        KineticProject p = svc.project(q, 0.0, StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
        KineticPathfinder.Result kr = KineticPathfinder.find(FieldFrames.toInches(q.startXM),
                FieldFrames.toInches(q.startYM), 0.0, FieldFrames.toInches(q.goalXM), FieldFrames.toInches(q.goalYM),
                0.0, p, "red", false);
        assertTrue("Kinetic finds a path around the HIVE", kr.ok());
        KineticToPedro c = new KineticToPedro();
        PathResult r = new PathResult();
        assertTrue(c.convert(kr.path.waypoints, r) > 0);
        if (!c.lastApproximated()) {
            assertTrue(KineticToPedro.maxDeviationM(kr.path.waypoints, r) <= KineticToPedro.SHAPE_TOL_M + 1e-9);
        }
        assertEquals(q.goalXM, r.pointX[3 * r.segmentCount], 0.03);
    }

    @Test
    public void theCachedLegIsStraightCubics() {
        Detour d = new Detour();
        double y = StaticKeepOuts.HIVE_CY_M;
        d.plan(0.3, y, 3.3, y, StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M));
        PathResult r = new PathResult();
        int n = KineticToPedro.fromDetour(d, 0.3, y, r);
        assertEquals(d.count(), n);
        assertTrue(r.valid);
        for (int s = 0; s < n; s++) {
            int k = 3 * s;
            double mx = 0.5 * (r.pointX[k] + r.pointX[k + 3]);
            double my = 0.5 * (r.pointY[k] + r.pointY[k + 3]);
            assertEquals(mx, KineticToPedro.x(r, s, 0.5), 1e-9);
            assertEquals(my, KineticToPedro.y(r, s, 0.5), 1e-9);
        }
        assertEquals(d.length(), KineticToPedro.lengthM(r), 1e-6);
    }

    @Test
    public void theFirstHandleIsSeededByTheVelocity() {
        PathResult r = new PathResult();
        Detour d = new Detour();
        d.plan(0.5, 0.5, 2.0, 0.5, 0.4);
        KineticToPedro.fromDetour(d, 0.5, 0.5, r);
        KineticToPedro.seedStart(r, 0.0, 1.0, 0.9);
        assertEquals(0.5, r.pointX[1], 1e-12);
        assertEquals(0.5 + 0.3, r.pointY[1], 1e-9);
        double y1 = r.pointY[1];
        KineticToPedro.seedStart(r, 0.0, 0.1, 0.9);
        assertEquals("below the seed speed the handle is left alone", y1, r.pointY[1], 0.0);
    }

    @Test
    public void theSweepChecksTheFrameAndTheWalls() {
        double grow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
        double y = StaticKeepOuts.HIVE_CY_M;
        PathResult through = straight(0.3, y, 3.3, y);
        assertFalse(KineticToPedro.sweepClear(through, grow, StaticKeepOuts.HALF_SIDE_M, 0.0));
        PathResult clear = straight(0.5, 0.5, 3.0, 0.5);
        assertTrue(KineticToPedro.sweepClear(clear, grow, StaticKeepOuts.HALF_SIDE_M, 0.0));
        PathResult wall = straight(0.5, 0.1, 3.0, 0.1);
        assertFalse(KineticToPedro.sweepClear(wall, grow, StaticKeepOuts.HALF_SIDE_M, 0.0));
        // a start inside the set may leave it: the skipped start
        PathResult leaving = straight(0.5, 0.1, 0.5, 0.8);
        assertTrue(KineticToPedro.sweepClear(leaving, grow, StaticKeepOuts.HALF_SIDE_M, 0.2));
    }

    private static PathResult straight(double x0, double y0, double x1, double y1) {
        PathResult r = new PathResult();
        r.segmentCount = 1;
        r.valid = true;
        for (int i = 0; i <= 3; i++) {
            r.pointX[i] = x0 + (x1 - x0) * i / 3.0;
            r.pointY[i] = y0 + (y1 - y0) * i / 3.0;
        }
        return r;
    }
}
