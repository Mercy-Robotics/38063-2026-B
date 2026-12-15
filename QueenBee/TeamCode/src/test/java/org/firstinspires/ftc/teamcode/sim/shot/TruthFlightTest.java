package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.Crossing;
import org.firstinspires.ftc.teamcode.shot.FlightModel;
import org.junit.Test;

/**
 * The truth flight is its own integrator (it carries the spin as state and keeps flying through contacts), so it is
 * pinned to the robot's {@link FlightModel}: with the same coefficients and the same 0.5 ms step, the two agree within
 * 0.1 mm along a whole flight and at the plane crossing (M4-PLAN.md 6). Never the robot's fitted values in the sim: the
 * comparison is the only place the two share a ball.
 */
public class TruthFlightTest {
    /** Sea-level air at 20 C (SHOT-PHYSICS.md 6.4), from the robot's own formula. */
    private static final double RHO = org.firstinspires.ftc.teamcode.shot.AirSpec.seaLevel().rhoKgM3;

    private static final double TOL_M = 1.0e-4;

    @Test
    public void matchesFlightModelNoLift() {
        compare(0.025, 0.07112, 0.50, 0.0, 0.0);
        compare(0.043, 0.09144, 0.55, 0.0, 0.0);
    }

    @Test
    public void matchesFlightModelWithLift() {
        compare(0.025, 0.07112, 0.45, 1.0, 0.0);
        compare(0.043, 0.09144, 0.50, -0.5, 0.0);
    }

    @Test
    public void matchesFlightModelWithSpinDecay() {
        compare(0.025, 0.07112, 0.50, 1.0, 1.5);
        compare(0.043, 0.09144, 0.50, 1.2, 0.8);
    }

    private static void compare(double m, double d, double cd, double clScale, double tau) {
        AirSpec air = AirSpec.seaLevel();
        BallSpec b = new BallSpec(BallType.POLLEN, d, m, 0.635, cd, clScale, tau, 0.0, 0.0);
        FlightModel fm = new FlightModel(b, air, TruthFlight.STEP_S, 4000);
        fm.setStopBelowFloor(false);
        TruthFlight tf = new TruthFlight().ball(m, d, cd, clScale, tau, 0.635, air.rhoKgM3, air.gMps2);
        double el = Math.toRadians(58.0);
        double hd = Math.toRadians(20.0);
        double v = 8.0;
        double vx = v * Math.cos(el) * Math.cos(hd);
        double vy = v * Math.cos(el) * Math.sin(hd);
        double vz = v * Math.sin(el);
        double wb = 120.0;
        // backspin about normalize(v x z) plus a little z spin (a turning robot)
        double n = Math.hypot(vx, vy);
        double wx = wb * vy / n;
        double wy = -wb * vx / n;
        double wz = 1.5;
        fm.setLaunch(0.3, 0.4, 0.45, vx, vy, vz, wx, wy, wz);
        tf.launch(0.3, 0.4, 0.45, vx, vy, vz, wx, wy, wz);
        double worst = 0.0;
        for (int i = 0; i < 2400; i++) {          // 1.2 s
            fm.step();
            tf.step(TruthFlight.STEP_S);
            double dx = fm.px() - tf.s[0];
            double dy = fm.py() - tf.s[1];
            double dz = fm.pz() - tf.s[2];
            worst = Math.max(worst, Math.sqrt(dx * dx + dy * dy + dz * dz));
        }
        assertTrue("worst " + worst * 1000.0 + " mm", worst < TOL_M);

        // the plane crossing (a CELL-like plane tilted 60 deg, facing the shooter)
        fm.setLaunch(0.3, 0.4, 0.45, vx, vy, vz, wx, wy, wz);
        tf.launch(0.3, 0.4, 0.45, vx, vy, vz, wx, wy, wz);
        double cx = 0.3 + 2.2 * Math.cos(hd);
        double cy = 0.4 + 2.2 * Math.sin(hd);
        double cz = 1.45;
        double nx = -Math.cos(Math.toRadians(30)) * Math.cos(hd);
        double ny = -Math.cos(Math.toRadians(30)) * Math.sin(hd);
        double nz = Math.sin(Math.toRadians(30));
        Crossing c = new Crossing();
        double[] out = new double[7];
        boolean a = fm.runToPlane(cx, cy, cz, nx, ny, nz, 2.0, c);
        boolean bb = tf.flyToPlane(cx, cy, cz, nx, ny, nz, 2.0, out);
        assertEquals(a, bb);
        if (a) {
            assertEquals(c.x, out[0], TOL_M);
            assertEquals(c.y, out[1], TOL_M);
            assertEquals(c.z, out[2], TOL_M);
            assertEquals(c.tS, out[3], 1e-5);
        }
    }

    /** The lift curve is SHOT-PHYSICS.md 4.4's (the same as {@code BallSpec.clCurve}). */
    @Test
    public void liftCurveMatches() {
        for (double s = 0.0; s < 0.5; s += 0.013) {
            assertEquals(BallSpec.clCurve(s), TruthFlight.liftCurve(s), 1e-15);
        }
    }

    /** Buoyancy is in: g_eff = g (1 - rho V / m). */
    @Test
    public void buoyancyIsIn() {
        TruthFlight tf = new TruthFlight().ball(0.025, 0.07112, 0.5, 0.0, 0.0, 0.635, RHO, 9.80665);
        double vol = 4.0 / 3.0 * Math.PI * Math.pow(0.07112 / 2, 3);
        assertEquals(9.80665 * (1.0 - RHO * vol / 0.025), tf.gEff(), 1e-12);
    }
}
