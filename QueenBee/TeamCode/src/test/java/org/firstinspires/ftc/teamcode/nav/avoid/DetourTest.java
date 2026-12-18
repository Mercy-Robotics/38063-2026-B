package org.firstinspires.ftc.teamcode.nav.avoid;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The HIVE detour (AUTONOMY.md 7): straight when clear, around the padded frame corners otherwise, every leg clear of
 * the grown frame; around robot circles when a route clears them, the shortest frame-clear route (flagged) when none
 * does; a circle holding the start counts only out to just inside it; bounded points.
 */
public class DetourTest {
    static final double GROW = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);

    private static void assertLegsClear(Detour d, double sx, double sy) {
        double px = sx;
        double py = sy;
        for (int i = 0; i < d.count(); i++) {
            assertFalse("leg " + i + " clips the grown frame", StaticKeepOuts.segmentHitsHive(px, py, d.x(i), d.y(i),
                    GROW));
            px = d.x(i);
            py = d.y(i);
        }
    }

    private static double closest(Detour d, double sx, double sy, double cx, double cy) {
        double best = Double.POSITIVE_INFINITY;
        double px = sx;
        double py = sy;
        for (int i = 0; i < d.count(); i++) {
            best = Math.min(best, Detour.segmentDistance(px, py, d.x(i), d.y(i), cx, cy));
            px = d.x(i);
            py = d.y(i);
        }
        return best;
    }

    @Test
    public void straightWhenTheLineIsClear() {
        Detour d = new Detour();
        d.plan(0.5, 0.5, 3.0, 0.5, GROW);
        assertTrue(d.direct());
        assertEquals(0, d.corners());
        assertEquals(2.5, d.length(), 1e-9);
        assertEquals(3.0, d.x(d.count() - 1), 1e-12);
    }

    @Test
    public void aroundTheFrameWhenTheLineCrossesIt() {
        Detour d = new Detour();
        double y = StaticKeepOuts.HIVE_CY_M;
        d.plan(0.3, y, 3.3, y, GROW);
        assertFalse(d.direct());
        assertTrue(d.corners() >= 2);
        assertTrue(d.length() > 3.0);
        assertLegsClear(d, 0.3, y);
        assertEquals(3.3, d.x(d.count() - 1), 1e-12);
        assertEquals(y, d.y(d.count() - 1), 1e-12);
    }

    @Test
    public void routesAroundARobotCircleWhenOneClears() {
        Detour d = new Detour();
        d.circleX[0] = 1.75;
        d.circleY[0] = 0.5;
        d.circleR[0] = 0.3;
        d.useCircles(1);
        d.plan(0.5, 0.5, 3.0, 0.5, GROW);
        assertTrue(d.circlesClear());
        assertTrue(d.length() > 2.5);
        assertTrue(closest(d, 0.5, 0.5, 1.75, 0.5) >= 0.3);
        assertLegsClear(d, 0.5, 0.5);
    }

    @Test
    public void flagsTheRouteWhenNoRouteClearsTheCircles() {
        Detour d = new Detour();
        d.circleX[0] = 3.2;
        d.circleY[0] = 0.5;
        d.circleR[0] = 0.2;
        d.circleX[1] = 3.45;
        d.circleY[1] = 0.8;
        d.circleR[1] = 0.2;
        d.useCircles(2);
        // the goal sits in a pocket the two circles close from the west and the north
        d.plan(0.5, 0.5, 3.45, 0.5, GROW);
        assertFalse(d.circlesClear());
        assertTrue("still a frame-clear route", d.count() > 0);
        assertLegsClear(d, 0.5, 0.5);
        d.useCircles(0);
        d.plan(0.5, 0.5, 3.45, 0.5, GROW);
        assertTrue(d.circlesClear());
    }

    @Test
    public void aCircleHoldingTheStartCountsOnlyToJustInsideIt() {
        Detour d = new Detour();
        d.circleX[0] = 0.4;
        d.circleY[0] = 0.5;
        d.circleR[0] = 0.5;
        d.useCircles(1);
        d.plan(0.5, 0.5, 3.0, 0.5, GROW);
        assertTrue("moving away from a robot beside us is free", d.circlesClear());
        assertTrue(d.direct());
    }

    /**
     * A start inside the grown frame beside a leg whose straight line out keeps the half side off the frame but not the
     * half diagonal (the drive-team SCORE_SPOT assist that clipped a leg while it turned, AUTONOMY-BENCHMARK.md 5):
     * it leaves through the nearest face first.
     */
    @Test
    public void aStartBesideALegLeavesThroughTheFaceWhenATurningCornerCouldReachIt() {
        double grow = StaticKeepOuts.hiveGrowM(StaticKeepOuts.DEFAULT_HIVE_MARGIN_M);
        double sx = 0.912;
        double sy = 1.541;
        double gx = 1.040;
        double gy = 0.569;
        assertTrue("the start is inside the grown frame", StaticKeepOuts.insideHive(sx, sy, grow));
        assertFalse("a half-side check would go straight", StaticKeepOuts.segmentHitsHive(sx, sy, gx, gy,
                StaticKeepOuts.HALF_SIDE_M));
        Detour d = new Detour();
        assertTrue("it leaves through the face first", d.plan(sx, sy, gx, gy, grow) >= 2);
        assertFalse(d.direct());
        // a start whose straight line keeps the half diagonal off still goes straight
        double far = StaticKeepOuts.HIVE_CX_M - StaticKeepOuts.HIVE_HALF_X_M - StaticKeepOuts.HALF_DIAGONAL_M - 0.01;
        assertTrue(StaticKeepOuts.insideHive(far, StaticKeepOuts.HIVE_CY_M, grow));
        assertEquals(1, d.plan(far, StaticKeepOuts.HIVE_CY_M, far - 0.5, 0.4, grow));
    }

    @Test
    public void boundedPoints() {
        Detour d = new Detour();
        for (int i = 0; i < 50; i++) {
            double a = i * 0.37;
            double sx = StaticKeepOuts.HIVE_CX_M + 1.5 * Math.cos(a);
            double sy = StaticKeepOuts.HIVE_CY_M + 1.5 * Math.sin(a);
            double gx = StaticKeepOuts.HIVE_CX_M - 1.5 * Math.cos(a + 0.4);
            double gy = StaticKeepOuts.HIVE_CY_M - 1.5 * Math.sin(a + 0.4);
            int n = d.plan(sx, sy, gx, gy, GROW);
            assertTrue(n >= 1 && n <= Detour.MAX_POINTS);
            assertLegsClear(d, sx, sy);
        }
    }
}
