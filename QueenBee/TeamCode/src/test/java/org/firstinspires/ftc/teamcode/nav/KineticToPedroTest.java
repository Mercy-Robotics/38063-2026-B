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
        assertEquals(1, KineticToPedro.convert(w, r));
        assertTrue(r.valid);
        assertEquals(PathResult.OK, r.reason);
        assertEquals(10 * M, r.pointX[0], 1e-12);
        assertEquals(20 * M, r.pointX[1], 1e-12);
        assertEquals(30 * M, r.pointX[2], 1e-12);
        assertEquals(40 * M, r.pointX[3], 1e-12);
        assertEquals(30 * M, r.lengthM, 1e-9);
        assertEquals(0, KineticToPedro.convert(w.subList(0, 1), new PathResult()));
    }

    @Test
    public void tooManyAnchorsAreApproximatedWithTheEndsKept() {
        List<KineticPath.Waypoint> w = new ArrayList<>();
        int n = PathResult.MAX_SEGMENTS + 6;
        for (int i = 0; i < n; i++) {
            w.add(wp(10 + 5 * i, 30 + 3 * Math.sin(i), null, null));
        }
        PathResult r = new PathResult();
        assertEquals(PathResult.MAX_SEGMENTS, KineticToPedro.convert(w, r));
        assertEquals(10 * M, r.pointX[0], 1e-12);
        assertEquals(w.get(n - 1).ax * M, r.pointX[3 * PathResult.MAX_SEGMENTS], 1e-12);
    }

    @Test
    public void aLiveKineticPathKeepsItsShape() {
        PathService svc = new PathService();
        PathRequest q = new PathRequest();
        q.startXM = 0.4;
        q.startYM = StaticKeepOuts.HIVE_CY_M;
        q.goalXM = 3.2;
        q.goalYM = StaticKeepOuts.HIVE_CY_M + 0.2;
        KineticProject p = svc.project(q, 0.0);
        KineticPathfinder.Result kr = KineticPathfinder.find(FieldFrames.toInches(q.startXM),
                FieldFrames.toInches(q.startYM), 0.0, FieldFrames.toInches(q.goalXM), FieldFrames.toInches(q.goalYM),
                0.0, p, "red", false);
        assertTrue("Kinetic finds a path around the HIVE", kr.ok());
        PathResult r = new PathResult();
        assertTrue(KineticToPedro.convert(kr.path.waypoints, r) > 0);
        if (kr.path.waypoints.size() - 1 <= PathResult.MAX_SEGMENTS) {
            assertTrue(maxDeviationM(kr.path.waypoints, r) <= 0.25 * M + 1e-9);
        }
        assertEquals(q.goalXM, r.pointX[3 * r.segmentCount], 0.03);
    }

    @Test
    public void theCachedLegIsStraightCubics() {
        Detour d = new Detour();
        double y = StaticKeepOuts.HIVE_CY_M;
        d.plan(0.3, y, 3.3, y, StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M));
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
        double grow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.HIVE_MARGIN_M);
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

    /** The largest distance (m) from a sample of the Kinetic path (inches) to the converted path's dense samples. */
    private static double maxDeviationM(List<KineticPath.Waypoint> waypoints, PathResult r) {
        double worst = 0.0;
        for (int i = 0; i < waypoints.size() - 1; i++) {
            KineticPath.Waypoint a = waypoints.get(i);
            KineticPath.Waypoint b = waypoints.get(i + 1);
            double[] p1 = a.next != null ? a.next : new double[]{a.ax, a.ay};
            double[] p2 = b.prev != null ? b.prev : new double[]{b.ax, b.ay};
            for (int k = 0; k <= KineticToPedro.SAMPLES; k++) {
                double t = (double) k / KineticToPedro.SAMPLES;
                double kx = KineticToPedro.bez(a.ax, p1[0], p2[0], b.ax, t) * M;
                double ky = KineticToPedro.bez(a.ay, p1[1], p2[1], b.ay, t) * M;
                double best = Double.POSITIVE_INFINITY;
                int dense = KineticToPedro.SAMPLES * 8;
                for (int s = 0; s < r.segmentCount; s++) {
                    for (int j = 0; j <= dense; j++) {
                        double u = (double) j / dense;
                        best = Math.min(best,
                                Math.hypot(KineticToPedro.x(r, s, u) - kx, KineticToPedro.y(r, s, u) - ky));
                    }
                }
                worst = Math.max(worst, best);
            }
        }
        return worst;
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
