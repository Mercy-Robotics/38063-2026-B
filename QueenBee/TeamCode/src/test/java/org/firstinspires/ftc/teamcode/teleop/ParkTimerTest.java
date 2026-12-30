package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.junit.Test;

public class ParkTimerTest {
    private static final double EPS = 1e-9;
    private final TestView view = new TestView();
    private final ParkTimer timer = new ParkTimer(new AccelCaps(view));

    @Test
    public void trapezoidMath() {
        // a triangle: d below v^2/a
        assertEquals(2.0 * Math.sqrt(0.5 / 2.0), ParkTimer.trapezoid(0.5, 2.0, 2.0), EPS);
        // a trapezoid: 2 v/a + (d - v^2/a)/v
        assertEquals(2.0 * 1.0 / 2.0 + (3.0 - 0.5) / 1.0, ParkTimer.trapezoid(3.0, 1.0, 2.0), EPS);
        assertEquals(0.0, ParkTimer.trapezoid(0.0, 1.0, 2.0), EPS);
        assertEquals(Double.POSITIVE_INFINITY, ParkTimer.trapezoid(1.0, 1.0, 0.0), 0);
    }

    @Test
    public void straightRouteTimesFactorPlusSettle() {
        double x0 = 0.5;
        double y0 = 0.6;
        double t = timer.pTime(x0, y0, 0, 0, x0 + 1.0, y0, 1.0, 0.0, false, false, false);
        assertFalse(timer.viaCorner());
        assertEquals(1.0, timer.distanceM(), EPS);
        double a = timer.accel(1.0);
        double want = 1.15 * ParkTimer.trapezoid(1.0, timer.cruiseMps(), a) + 0.3;
        assertEquals(want, t, EPS);
        assertTrue("the lift-up box is the careful one", timer.accel(1.0) <= timer.accel(0.0) + EPS);
    }

    @Test
    public void thePredictedPoseLeadsByPointEightSeconds() {
        double t0 = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, 0.0, false, false, false);
        double t1 = timer.pTime(0.5, 0.6, 0.5, 0, 1.5, 0.6, 1.0, 0.0, false, false, false);
        assertEquals(1.0 - 0.5 * ParkTimer.PREDICT_S, timer.distanceM(), EPS);
        assertTrue(t1 < t0);
    }

    @Test
    public void liftShovelAndFlowerAddTheirTimes() {
        double base = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, 0.0, false, false, false);
        double lift = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, 0.1, true, false, false);
        assertEquals(0.1 / ParkTimer.LIFT_DOWN_MPS + ParkTimer.LIFT_SETTLE_S, lift - base, EPS);
        double liftUnknown = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, Double.NaN, true, false, false);
        assertEquals(QbConfig.Lift.TRAVEL_M / ParkTimer.LIFT_DOWN_MPS + ParkTimer.LIFT_SETTLE_S, liftUnknown - base,
                EPS);
        double shovel = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, 0.0, false, true, false);
        assertEquals(ParkTimer.MOVE_TIMEOUT_S, shovel - base, EPS);
        double flower = timer.pTime(0.5, 0.6, 0, 0, 1.5, 0.6, 1.0, 0.0, false, true, true);
        assertEquals(ParkTimer.FLOWER_BACK_OFF_S + ParkTimer.MOVE_TIMEOUT_S, flower - base, EPS);
    }

    @Test
    public void aRouteThroughTheHiveGoesAroundOneCorner() {
        double c = FieldFrames.HALF_M;
        double hy = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M + ParkTimer.SWEPT_M;
        double x0 = c;
        double y0 = c + hy + 0.4;
        double y1 = c - hy - 0.4;
        double hx = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M + ParkTimer.SWEPT_M;
        // across the keep-out: two corners of one side
        timer.route(x0, y0, x0, y1);
        assertTrue(timer.viaCorner());
        assertEquals(2, timer.corners());
        assertTrue(timer.distanceM() > (y0 - y1));
        assertFalse(ParkTimer.segmentHitsBox(x0, y0, timer.cornerXs[0], timer.cornerYs[0], c - hx, c - hy, c + hx, c + hy));
        assertFalse(ParkTimer.segmentHitsBox(timer.cornerXs[1], timer.cornerYs[1], x0, y1, c - hx, c - hy, c + hx, c + hy));
        double t = timer.pTime(x0, y0, 0, 0, x0, y1, 0.0, 0.0, false, false, false);
        double a = timer.accel(0.0);
        double v = timer.cruiseMps();
        double d1 = Math.hypot(timer.cornerXs[0] - x0, timer.cornerYs[0] - y0);
        double d2 = Math.hypot(timer.cornerXs[1] - timer.cornerXs[0], timer.cornerYs[1] - timer.cornerYs[0]);
        double d3 = Math.hypot(x0 - timer.cornerXs[1], y1 - timer.cornerYs[1]);
        assertEquals(1.15 * (ParkTimer.trapezoid(d1, v, a) + ParkTimer.trapezoid(d2, v, a)
                + ParkTimer.trapezoid(d3, v, a)) + 0.3, t, EPS);
        // past one corner: a single corner
        double xa = c - hx - 0.3;
        double ya = c + hy - 0.2;
        double xb = c - hx + 0.4;
        double yb = c - hy - 0.3;
        timer.route(xa, ya, xb, yb);
        assertTrue(timer.viaCorner());
        assertEquals(1, timer.corners());
        assertFalse(ParkTimer.segmentHitsBox(xa, ya, timer.cornerXs[0], timer.cornerYs[0], c - hx, c - hy, c + hx, c + hy));
        assertFalse(ParkTimer.segmentHitsBox(timer.cornerXs[0], timer.cornerYs[0], xb, yb, c - hx, c - hy, c + hx, c + hy));
        // a clear line: straight
        timer.route(0.3, 0.3, 0.3, 3.0);
        assertFalse(timer.viaCorner());
        assertEquals(0, timer.corners());
    }

    @Test
    public void aStartBesideTheHiveCountsTheWayOut() {
        double c = FieldFrames.HALF_M;
        double hx = 0.5 * FieldConfig.HIVE_FRAME_WIDTH_M;
        double hy = 0.5 * FieldConfig.HIVE_FRAME_DEPTH_M;
        // inside the grown keep-out, just clear of the frame; the goal is past the frame's far side
        double x = c + hx - 0.1;
        double y = c - hy - 0.2;
        double sx = c - hx - 0.8;
        double sy = c + 0.6;
        timer.route(x, y, sx, sy);
        assertTrue(timer.viaCorner());
        assertTrue("out first", timer.cornerYs[0] < y);
        assertTrue(timer.distanceM() > Math.hypot(sx - x, sy - y) + 0.2);
        // a goal straight away from the frame stays straight
        timer.route(x, y, x, 0.3);
        assertFalse(timer.viaCorner());
        assertEquals(y - 0.3, timer.distanceM(), EPS);
    }
}
