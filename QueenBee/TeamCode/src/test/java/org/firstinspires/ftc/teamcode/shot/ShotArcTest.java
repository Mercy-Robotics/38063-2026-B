package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * ShotArc (SHOT-PHYSICS.md 9.6, 18; M4-PLAN.md 1.1): 60 points (a float[180]) equally spaced in time from the release to
 * the plane crossing, each within 1 mm of the flight model run with a fine step to the same time.
 */
public class ShotArcTest {
    @Test
    public void sixtyPointsWithinAMillimeterOfTheFlightModel() {
        ShotArc arc = new ShotArc();
        assertEquals(60, ShotArc.POINTS);
        assertEquals(180, arc.xyz.length);
        for (int piece = 0; piece < 2; piece++) {
            FlightModel f = new FlightModel(ShotFixtures.ball(piece), ShotFixtures.air(), MovingShotSolver.CHECK_STEP_S,
                    FlightModel.DEFAULT_MAX_STEPS);
            double spin = 60.0 + 20.0 * piece;
            f.setLaunch(0.2, 0.3, 0.45, 5.0, 2.0, 5.5, 0.4 * spin, -spin, 0.0);
            Crossing c = new Crossing();
            assertTrue(f.runToPlane(2.0, 1.0, 1.45, -0.6, -0.3, 0.75, 1.2, c));
            assertTrue(c.found);
            arc.fill(f);
            assertEquals(60, arc.count);
            // the first point is the release, the last the crossing
            assertEquals(0.2, arc.x(0), 1e-6);
            assertEquals(0.45, arc.z(0), 1e-6);
            assertEquals(c.x, arc.x(59), 1e-3);
            assertEquals(c.y, arc.y(59), 1e-3);
            assertEquals(c.z, arc.z(59), 1e-3);
            // the truth: the same launch with a step that lands on each sample time
            int sub = 40;
            double dt = c.tS / 59.0 / sub;
            FlightModel ref = new FlightModel(ShotFixtures.ball(piece), ShotFixtures.air(), dt, 60 * sub + 10);
            ref.setRecordHistory(false);
            ref.setLaunch(0.2, 0.3, 0.45, 5.0, 2.0, 5.5, 0.4 * spin, -spin, 0.0);
            for (int i = 0; i < 60; i++) {
                if (i > 0) {
                    for (int k = 0; k < sub; k++) {
                        ref.step();
                    }
                }
                double e = Math.sqrt(sq(arc.x(i) - ref.px()) + sq(arc.y(i) - ref.py()) + sq(arc.z(i) - ref.pz()));
                assertTrue("point " + i + " off by " + e, e < 0.001);
            }
        }
    }

    @Test
    public void copyAndClear() {
        ShotArc a = new ShotArc();
        a.xyz[5] = 1.5f;
        a.count = 60;
        ShotArc b = new ShotArc();
        b.copyFrom(a);
        assertEquals(1.5, b.z(1), 0.0);
        assertEquals(60, b.count);
        b.clear();
        assertEquals(0, b.count);
    }

    private static double sq(double x) {
        return x * x;
    }
}
