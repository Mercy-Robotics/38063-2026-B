package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.junit.Test;

/**
 * The M1 gate (ARCHITECTURE.md 22 M1, M1-PLAN.md 1 and 5.4): the real {@code Robot} in the sim drives a 1.2 m square
 * under real Pedro 3.0.1 (verdict V1, {@code docs/m1/PEDRO-SPIKE.md}) through {@code PedroBridge}, each leg ended by
 * {@code LegEnd}, in IDEAL and CHARGED timing, on the full mecanum plant and on the simple check plant. The true pose
 * must end within 25 mm and 2 deg of the start [est]. Every run prints its summary line.
 */
public class SimSquareTest {
    static final double END_TOL_M = 0.025;
    static final double END_TOL_DEG = 2.0;

    @Test
    public void squareIdealFullPlant() {
        square(SimTiming.Mode.IDEAL, DrivePlant.Model.FULL, 11);
    }

    @Test
    public void squareChargedFullPlant() {
        square(SimTiming.Mode.CHARGED, DrivePlant.Model.FULL, 12);
    }

    @Test
    public void squareIdealSimplePlant() {
        square(SimTiming.Mode.IDEAL, DrivePlant.Model.SIMPLE, 13);
    }

    @Test
    public void squareChargedSimplePlant() {
        square(SimTiming.Mode.CHARGED, DrivePlant.Model.SIMPLE, 14);
    }

    /** Review finding 10: a square at a start heading far from 0 exercises the seed-offset rotation. */
    @Test
    public void squareAtStartHeadingTwoPointFive() {
        turningSquare(2.5, 0.0, 21);
    }

    @Test
    public void squareAtStartHeadingMinusTwo() {
        turningSquare(-2.0, 0.0, 22);
    }

    /** Each leg turns 90 deg, and the third leg crosses +/-pi: the heading wrap and the velocity handed to Pedro. */
    @Test
    public void squareTurningNinetyPerLegAcrossPi() {
        turningSquare(0.0, StrictMath.PI / 2.0, 23);
    }

    /** A square whose start heading is {@code h0}; each leg adds {@code turn} to the target heading. */
    private static void turningSquare(double h0, double turn, long seed) {
        SimKineticPort kinetic = new SimKineticPort();
        SimWorld.Options o = new SimWorld.Options().seed(seed);
        o.start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, h0);
        Scenarios.PedroRun run = Scenarios.pedro(o, SimTiming.Mode.IDEAL, kinetic);
        run.runner.loops(20);
        run.runner.phase(org.firstinspires.ftc.teamcode.io.MatchInputs.Phase.RUNNING);
        run.runner.loops(3);
        double s = Scenarios.SQUARE_SIDE_M;
        double x0 = Scenarios.SQUARE_X0;
        double y0 = Scenarios.SQUARE_Y0;
        double[][] c = {{x0, y0}, {x0 + s, y0}, {x0 + s, y0 + s}, {x0, y0 + s}, {x0, y0}};
        double h = h0;
        for (int i = 0; i < 4; i++) {
            double next = Angles.normalize(h + turn);
            assertEquals("leg " + (i + 1), LegEnd.State.ARRIVED, run.leg(c[i][0], c[i][1], h, c[i + 1][0],
                    c[i + 1][1], next));
            h = next;
        }
        SimChassis ch = run.runner.world.chassis;
        double err = Math.sqrt(sq(ch.xM - x0) + sq(ch.yM - y0));
        double hErr = StrictMath.toDegrees(Math.abs(Angles.error(h, ch.headingRad)));
        String summary = run.runner.summary("Pedro 3.0.1 (real, V1)");
        System.out.println(summary + " | turning square h0 " + h0 + " turn " + turn + ": end "
                + Math.round(err * 10000) / 10.0 + " mm, " + Math.round(hErr * 100) / 100.0 + " deg");
        assertTrue(summary + ": end " + err * 1000 + " mm from the start", err <= END_TOL_M);
        assertTrue(summary + ": end " + hErr + " deg off", hErr <= END_TOL_DEG);
        assertFalse("Pedro never failed", run.bridge.failed());
        assertEquals("no NaN drive power", 0, run.runner.robot.outputs().drive.nanCount());
    }

    private static void square(SimTiming.Mode mode, DrivePlant.Model model, long seed) {
        SimKineticPort kinetic = new SimKineticPort();
        LegEnd.State[] legs = new LegEnd.State[4];
        // Pinned to the middle case (M2 G12): the "estimated costs" check below stays true once fieldlab.json fills.
        Scenarios.PedroRun run = Scenarios.driveSquare(new SimWorld.Options().seed(seed).drive(model)
                .costTable(IoCostTable.middleCase()), mode, kinetic, legs);
        SimChassis c = run.runner.world.chassis;
        double err = Math.sqrt(sq(c.xM - Scenarios.SQUARE_X0) + sq(c.yM - Scenarios.SQUARE_Y0));
        double hErr = StrictMath.toDegrees(Math.abs(Angles.normalize(c.headingRad)));
        String summary = run.runner.summary("Pedro 3.0.1 (real, V1)");
        System.out.println(summary + " | square end " + Math.round(err * 10000) / 10.0 + " mm, "
                + Math.round(hErr * 100) / 100.0 + " deg");
        for (int i = 0; i < 4; i++) {
            assertEquals(summary + ": leg " + (i + 1), LegEnd.State.ARRIVED, legs[i]);
        }
        assertTrue(summary + ": end " + err * 1000 + " mm from the start", err <= END_TOL_M);
        assertTrue(summary + ": end " + hErr + " deg off", hErr <= END_TOL_DEG);
        assertFalse("Pedro never failed", run.bridge.failed());
        assertEquals("4 paths started", 4, run.bridge.pathsStarted());
        assertEquals("Pedro asked for no pose write or reset", 0, run.bridge.localizerRequests());
        assertEquals("no NaN drive power", 0, run.runner.robot.outputs().drive.nanCount());
        assertEquals("Field/Truth every loop", run.runner.loopCount(), kinetic.truthPoses);
        if (mode == SimTiming.Mode.CHARGED) {
            assertTrue(summary, summary.contains("estimated costs"));
        }
    }

    private static double sq(double v) {
        return v * v;
    }
}
