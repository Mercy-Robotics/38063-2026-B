package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.Test;

/**
 * Pedro's linear heading on the pinned 3.0.1 (AUTO-SPIN.md 6.1 and 8, the M1/M3 item; M1-PLAN.md 5.1 point 5): a path
 * with {@code linear(0, 90 deg)} faces 0 deg at its start and 90 deg at its end. A probe reported piecewise-heading
 * fixes in 3.0.2, so this must pass again before any move past 3.0.1.
 */
public class PedroHeadingInterpTest {
    private static final double TOL = 1e-9;
    private static final double QUARTER = Math.PI / 2.0;

    @Test
    public void linearZeroToNinetyStartsAtZeroAndEndsAtNinety() {
        Path p = Paths.line(new Pose(10, 20, 0), new Pose(58, 20, QUARTER)).linear(0.0, QUARTER);
        assertEquals("start heading", 0.0, p.get(0.0).heading(), TOL);
        assertEquals("end heading", QUARTER, p.get(1.0).heading(), TOL);
        assertEquals("end pose heading", QUARTER, p.endPose().heading(), TOL);
        double mid = p.get(0.5).heading();
        assertEquals("halfway heading (evenly turned)", QUARTER / 2.0, mid, 1e-6);
    }

    @Test
    public void linearTurnsTheShortWayAcrossPlusMinusPi() {
        // 170 deg to -170 deg is a 20 deg turn through 180, not 340 the long way (Pedro's linear goes the short way).
        double a = Math.toRadians(170);
        double b = Math.toRadians(-170);
        Path p = Paths.line(new Pose(0, 0, a), new Pose(40, 0, b)).linear(a, b);
        double mid = p.get(0.5).heading();
        assertEquals("halfway heading is 180 deg", Math.PI, Math.abs(normalize(mid)), 1e-6);
    }

    private static double normalize(double r) {
        double w = r % (2 * Math.PI);
        if (w <= -Math.PI) {
            w += 2 * Math.PI;
        } else if (w > Math.PI) {
            w -= 2 * Math.PI;
        }
        return w;
    }
}
