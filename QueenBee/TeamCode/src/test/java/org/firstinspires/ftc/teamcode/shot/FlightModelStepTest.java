package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 6.2: the check's 5 ms step against the 0.5 ms reference at a CELL-like plane, 50 shots
 * across the surface, within 0.5 mm; the plane crossing is the cubic Hermite curve with 3 secant steps.
 */
public class FlightModelStepTest {
    @Test
    public void fiveMillisecondStepsMatchTheReference() {
        Random rnd = new Random(4);
        Crossing coarse = new Crossing();
        Crossing fine = new Crossing();
        double worst = 0.0;
        int shots = 0;
        while (shots < 50) {
            int piece = shots % 2;
            BallSpec b = ShotFixtures.ball(piece).withAero(0.5, 1.0); // lift on, so the Magnus path is checked too
            double theta = Math.toRadians(30 + 45 * rnd.nextDouble());
            double v = 5.0 + 5.5 * rnd.nextDouble();
            double w = 0.11 * v / b.radiusM;
            // a 60 deg CELL-like plane 1.0 m above the release, facing back toward the shooter
            double cx = 1.0 + 3.0 * rnd.nextDouble();
            double nx = -Math.cos(Math.toRadians(30));
            double nz = Math.sin(Math.toRadians(30));
            FlightModel f5 = new FlightModel(b, AirSpec.seaLevel(), 0.005, 400);
            FlightModel f05 = new FlightModel(b, AirSpec.seaLevel(), 0.0005, 4000);
            f5.setLaunch(0, 0, 0, v * Math.cos(theta), 0, v * Math.sin(theta), 0, -w, 0);
            f05.setLaunch(0, 0, 0, v * Math.cos(theta), 0, v * Math.sin(theta), 0, -w, 0);
            // the ball enters going down and forward: normal (cos 30 back, sin 30 up) faces it from above
            boolean a = f5.runToPlane(cx, 0, 1.0, nx, 0, nz, 2.0, coarse);
            boolean bb = f05.runToPlane(cx, 0, 1.0, nx, 0, nz, 2.0, fine);
            assertEquals(a, bb);
            if (!a) {
                continue;
            }
            double d = Math.sqrt(sq(coarse.x - fine.x) + sq(coarse.y - fine.y) + sq(coarse.z - fine.z));
            worst = Math.max(worst, d);
            assertEquals(fine.tS, coarse.tS, 1e-5);
            assertEquals(fine.vz, coarse.vz, 1e-4);
            shots++;
        }
        assertTrue("worst " + worst * 1000 + " mm", worst <= 0.0005);
    }

    @Test
    public void hermiteCrossingSolvesTheCubicBetweenSteps() {
        // a state pair on a known, gently curved cubic path (as a flight step is) x(t) = t, z(t) = 1 - t - 0.05 t^3 over
        // [0, 1]: the Hermite curve is that cubic; it crosses z = 0.5 where t + 0.05 t^3 = 0.5
        double[] a = {0, 0, 1, 1, 0, -1};
        double[] b = {1, 0, -0.05, 1, 0, -1.15};
        Crossing c = new Crossing();
        FlightModel.hermiteCrossing(a, 0.0, b, 1.0, 0, 0, 0.5, 0, 0, 1, c);
        double t = 0.5;
        for (int i = 0; i < 50; i++) {
            t -= (t + 0.05 * t * t * t - 0.5) / (1 + 0.15 * t * t);
        }
        assertTrue(c.found);
        assertEquals(t, c.tS, 1e-4);
        assertEquals(t, c.x, 1e-4);
        assertEquals(0.5, c.z, 1e-4);
        assertEquals(-1 - 0.15 * t * t, c.vz, 1e-3);
        // the time is inside the step even at a tangent-like pass
        FlightModel.hermiteCrossing(a, 2.0, b, 2.005, 0, 0, 0.5, 0, 0, 1, c);
        assertTrue(c.tS >= 2.0 && c.tS <= 2.005);
    }

    @Test
    public void runsStopAtTheCapAndTheFloor() {
        FlightModel f = new FlightModel(ShotFixtures.pollen(), AirSpec.seaLevel(), 0.005);
        Crossing c = new Crossing();
        f.setLaunch(0, 0, 0.4, 3, 0, 3, 0, 0, 0);
        // a plane the ball never reaches: the run ends on the floor
        assertTrue(!f.runToPlane(100, 0, 0, -1, 0, 0, 10, c));
        assertTrue(f.pz() < 0);
        assertTrue(f.lastStepCount() < FlightModel.DEFAULT_MAX_STEPS);
        // with the floor off, the 250-step cap ends it
        f.setStopBelowFloor(false);
        f.setLaunch(0, 0, 0.4, 3, 0, 3, 0, 0, 0);
        assertTrue(!f.runToPlane(100, 0, 0, -1, 0, 0, 10, c));
        assertEquals(FlightModel.DEFAULT_MAX_STEPS, f.lastStepCount());
        assertTrue(!c.found);
    }

    @Test
    public void sampleArcFollowsTheStoredSteps() {
        FlightModel f = new FlightModel(ShotFixtures.pollen(), AirSpec.seaLevel(), 0.005);
        FlightModel ref = new FlightModel(ShotFixtures.pollen(), AirSpec.seaLevel(), 0.0005, 5000);
        Crossing c = new Crossing();
        f.setLaunch(0, 0, 0.45, 7.37 * Math.cos(0.909), 0, 7.37 * Math.sin(0.909), 0, -20, 0);
        assertTrue(f.runToPlane(3.556, 0, 0, -1, 0, 0, 2.0, c));
        float[] xyz = new float[60 * 3];
        f.sampleArc(60, xyz);
        assertEquals(0.0, xyz[0], 1e-6);
        assertEquals(0.45, xyz[2], 1e-6);
        assertEquals(c.x, xyz[59 * 3], 1e-4);
        assertEquals(c.z, xyz[59 * 3 + 2], 1e-4);
        // every sample against a 0.5 ms reference run, read linearly between its steps: within 1 mm (ShotArc)
        double[] a = new double[6];
        double[] b = new double[6];
        for (int i = 1; i < 60; i++) {
            double ts = c.tS * i / 59.0;
            ref.setLaunch(0, 0, 0.45, 7.37 * Math.cos(0.909), 0, 7.37 * Math.sin(0.909), 0, -20, 0);
            while (ref.t() + 0.0005 <= ts) {
                ref.step();
            }
            ref.state(a);
            double ta = ref.t();
            ref.step();
            ref.state(b);
            double u = (ts - ta) / (ref.t() - ta);
            for (int k = 0; k < 3; k++) {
                double want = a[k] + u * (b[k] - a[k]);
                assertEquals("sample " + i + " axis " + k, want, xyz[3 * i + k], 0.001);
            }
        }
    }

    private static double sq(double v) {
        return v * v;
    }
}
