package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/** The simulated driver's way around the HIVES, without a sim: a point that steps to each next waypoint. */
public class TeleOpNavTest {
    private static final double STEP_M = 0.02;

    @Test
    public void goesAroundBothHivesAndArrives() {
        double[][] starts = {{2.59, 0.88}, {3.2, 1.8}, {0.60, 1.20}};
        double[][] spots = {{1.51, 0.45}, {1.51, 3.21}};
        for (double[] from : starts) {
            for (double[] to : spots) {
                walk(from[0], from[1], to[0], to[1]);
            }
        }
    }

    private static void walk(double x, double y, double tx, double ty) {
        String name = "(" + x + ", " + y + ") to (" + tx + ", " + ty + ")";
        double walked = 0.0;
        while (Math.hypot(tx - x, ty - y) > STEP_M) {
            double[] w = TeleOpRun.Nav.waypoint(x, y, tx, ty);
            double d = Math.hypot(w[0] - x, w[1] - y);
            assertTrue(name + ": stuck at " + x + ", " + y, d > 1e-9);
            double k = Math.min(1.0, STEP_M / d);
            x += k * (w[0] - x);
            y += k * (w[1] - y);
            walked += k * d;
            assertFalse(name + ": into a frame at " + x + ", " + y, TeleOpRun.Nav.inKeepOut(x, y, 0.0));
            assertTrue(name + ": no progress", walked < 10.0);
        }
    }
}
