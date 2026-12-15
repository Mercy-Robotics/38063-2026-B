package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 4.4 and 6.1: the lift is along {@code w_hat x v}; backspin raises the path; clScale 0
 * (the shipped value) gives drag only; the CL(S) curve; spin decay and buoyancy signs.
 */
public class MagnusTest {
    private static final double TH = Math.toRadians(52.1);
    private static final double V = 7.37;

    private static Crossing fly(BallSpec b, double wx, double wy, double wz, boolean buoyancy) {
        FlightModel f = new FlightModel(b, AirSpec.seaLevel(), 0.001, 3000);
        f.setBuoyancy(buoyancy);
        f.setLaunch(0, 0, 0, V * Math.cos(TH), 0, V * Math.sin(TH), wx, wy, wz);
        Crossing c = new Crossing();
        assertTrue(f.runToPlane(3.556, 0, 0, -1, 0, 0, 3.0, c));
        return c;
    }

    @Test
    public void backspinLiftsTopspinDrops() {
        BallSpec b = ShotFixtures.pollen().withAero(0.5, 1.0);
        double w = 0.11 * V / b.radiusM;
        double none = fly(b, 0, 0, 0, true).z;
        double back = fly(b, 0, -w, 0, true).z;
        double top = fly(b, 0, w, 0, true).z;
        assertTrue("backspin " + back + " above " + none, back > none + 0.01);
        assertTrue("topspin " + top + " below " + none, top < none - 0.01);
        // a negative scale (inverse Magnus) turns the effect around
        BallSpec inverse = ShotFixtures.pollen().withAero(0.5, -1.0);
        assertTrue(fly(inverse, 0, -w, 0, true).z < none);
    }

    @Test
    public void liftIsAlongSpinAxisCrossVelocity() {
        // spin about +z, travel along +x: z x x = +y, so the ball curves left with a positive lift
        BallSpec b = ShotFixtures.pollen().withAero(0.5, 1.0);
        Crossing c = fly(b, 0, 0, 40, true);
        assertTrue("curves to +y: " + c.y, c.y > 0.01);
        Crossing d = fly(b, 0, 0, -40, true);
        assertEquals(-c.y, d.y, 1e-9);
        // the backspin helper: the axis to the right of the travel, normalize(v x z_hat)
        Vec3 axis = new Vec3();
        FlightModel.backspin(0, 3, 1, 10, axis);
        assertEquals(10, axis.x, 1e-12);
        assertEquals(0, axis.y, 1e-12);
        FlightModel.backspin(3, 0, 1, 10, axis);
        assertEquals(-10, axis.y, 1e-12);
        FlightModel.backspin(0, 0, 1, 10, axis);
        assertEquals(0, axis.norm(), 0.0);
    }

    @Test
    public void shippedScaleZeroIsDragOnly() {
        BallSpec shipped = ShotFixtures.pollen();
        assertEquals(0.0, shipped.clScale, 0.0);
        assertEquals(0.0, ShotFixtures.nectar().clScale, 0.0);
        double w = 0.11 * V / shipped.radiusM;
        Crossing spin = fly(shipped, 0, -w, 0, true);
        Crossing none = fly(shipped, 0, 0, 0, true);
        assertEquals(none.z, spin.z, 0.0);
        assertEquals(none.tS, spin.tS, 0.0);
    }

    @Test
    public void liftCurveIsTheBaseballFit() {
        assertEquals(0.0, BallSpec.clCurve(0.0), 0.0);
        assertEquals(0.075, BallSpec.clCurve(0.05), 1e-15);
        assertEquals(0.15, BallSpec.clCurve(0.1), 1e-15);
        assertEquals(0.09 + 0.6 * 0.2, BallSpec.clCurve(0.2), 1e-15);
        BallSpec b = ShotFixtures.pollen().withAero(0.5, 1.0);
        assertEquals(1.5 * 0.053, b.cl(0.053), 1e-15);
        assertEquals(-1.5 * 0.053, ShotFixtures.pollen().withAero(0.5, -1.0).cl(0.053), 1e-15);
    }

    @Test
    public void spinDecayLowersTheLiftAndBuoyancyRaisesThePath() {
        BallSpec b = ShotFixtures.pollen().withAero(0.5, 1.0);
        double w = 0.11 * V / b.radiusM;
        double steady = fly(b, 0, -w, 0, true).z;
        double decaying = fly(b.withSpinDecay(0.5), 0, -w, 0, true).z;
        double none = fly(b, 0, 0, 0, true).z;
        assertTrue("decay lowers the lift: " + decaying + " < " + steady, decaying < steady);
        assertTrue(decaying > none);
        // spin after 1 s with tau 0.5 s is exp(-2) of the start
        FlightModel f = new FlightModel(b.withSpinDecay(0.5), AirSpec.seaLevel(), 0.001, 3000);
        f.setStopBelowFloor(false);
        f.setLaunch(0, 0, 0, 1, 0, 1, 0, -w, 0);
        for (int i = 0; i < 1000; i++) {
            f.step();
        }
        assertEquals(w * Math.exp(-2.0), f.spinRadPerS(), 1e-9 * w);
        // buoyancy lifts the path (about 3 cm over the 140 in shot)
        double withB = fly(ShotFixtures.pollen(), 0, 0, 0, true).z;
        double without = fly(ShotFixtures.pollen(), 0, 0, 0, false).z;
        assertTrue(withB - without > 0.02);
    }
}
