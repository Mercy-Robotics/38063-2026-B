package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.MecanumMath;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

/**
 * The leg graph (AUTO-PLANNER.md 10.2, AUTONOMY.md 7): {@link LegGraph#legTimeS} within 15 % of the drive sim (the
 * production {@link DriveToPose} with its HIVE detour, at the profile's power scale, on the sim drivetrain), the
 * time-dependent route over blocks and windows, the {@code legs.bin} image round trip, both alliances mirrored, and the
 * queries allocation-free.
 */
public class LegGraphTest {
    static final double TOLERANCE = 0.15;

    private static LegGraph graph(Alliance a) {
        TuningShadow view = new TuningShadow();
        LegGraph.Profile p = new LegGraph.Profile(view);
        return new LegGraph(LegLibrary.build(a, LegGraph.defaultGrow(), p), new BlockMap(LegLibrary.NODES), p);
    }

    /** The sim's drive time from node {@code a} to node {@code b}: DriveToPose on the sim drivetrain. */
    private static double simTimeS(LegLibrary lib, int a, int b, double powerScale) {
        TuningShadow view = new TuningShadow();
        LegDrive drive = new LegDrive(new DriveToPose(new AccelCaps(view), view).useDetour(true));
        drive.goal(lib.nodeX(b), lib.nodeY(b), lib.nodeHeading(b), powerScale);
        SimKineticPort kinetic = new SimKineticPort();
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(31L + a * 17L + b).start(lib.nodeX(a),
                lib.nodeY(a), lib.nodeHeading(a)), SimTiming.Mode.IDEAL, kinetic, new RobotHooks().withDrive(drive));
        r.kind(MatchInputs.Kind.TELEOP);
        r.loops(20);
        r.phase(MatchInputs.Phase.RUNNING);
        for (int i = 0; i < 2000 && !drive.finished(); i++) {
            r.loop();
        }
        return drive.elapsedS();
    }

    @Test
    public void legTimesMatchTheDriveSimWithin15Percent() {
        LegGraph g = graph(Alliance.RED);
        LegLibrary lib = g.library();
        int[][] legs = {
            {LegLibrary.CORNER_AUD_WALL, LegLibrary.CORNER_AUD_FAR},
            {LegLibrary.SCORE_AUD_1, LegLibrary.SCORE_REAR_1},
            {LegLibrary.GARDEN_FRONT, LegLibrary.SCORE_AUD_0},
            {LegLibrary.LOADING_FRONT, LegLibrary.CENTER_AUD},
            {LegLibrary.FLOWER_WALL, LegLibrary.CORNER_REAR_FAR},
            {LegLibrary.SCORE_REAR_2, LegLibrary.GARDEN_FRONT},
            {LegLibrary.CENTER_REAR, LegLibrary.SCORE_AUD_2},
        };
        StringBuilder report = new StringBuilder("LEG-TIMES model vs drive sim");
        double worst = 0.0;
        for (int[] leg : legs) {
            int a = leg[0];
            int b = leg[1];
            double model = g.legTimeS(lib.nodeX(a), lib.nodeY(a), lib.nodeHeading(a), lib.nodeX(b), lib.nodeY(b),
                    lib.nodeHeading(b), false);
            double sim = simTimeS(lib, a, b, g.profile().powerScale());
            double err = Math.abs(model - sim) / sim;
            worst = Math.max(worst, err);
            report.append(String.format(Locale.ROOT, "%n  %s -> %s: %.2f m, %d corners, model %.2f s, sim %.2f s (%+.0f %%)",
                    LegLibrary.name(a), LegLibrary.name(b), lib.lengthM(a, b), lib.corners(a, b), model, sim,
                    100.0 * (model - sim) / sim));
            assertEquals("stored leg = query", lib.timeS(a, b, false), model, 1e-3);
        }
        System.out.println(report);
        assertTrue(String.format(Locale.ROOT, "worst leg error %.0f %%", 100 * worst), worst <= TOLERANCE);
    }

    @Test
    public void routesAroundBlocksAndPaysWindows() {
        LegGraph g = graph(Alliance.RED);
        int from = LegLibrary.GARDEN_FRONT;
        int to = LegLibrary.SCORE_REAR_1;
        double direct = g.route(from, to, 0.0, false);
        assertEquals(g.library().timeS(from, to, false), direct, 1e-6);
        assertEquals(2, g.pathLength());
        assertEquals(from, g.pathNode(0));
        assertEquals(to, g.pathNode(1));
        // block the direct edge: a two-leg route, never faster
        g.blocks().blockEdge(from, to, 100.0);
        double around = g.route(from, to, 0.0, false);
        assertTrue(around >= direct);
        assertTrue(g.pathLength() >= 3);
        // the block expires
        assertEquals(direct, g.route(from, to, 200.0, false) - 200.0, 1e-6);
        // a window cost on the direct edge
        g.blocks().clear();
        g.blocks().addWindow(from, to, 0.0, 50.0, 30.0);
        double paid = g.route(from, to, 0.0, false);
        assertTrue(paid > direct && paid <= direct + 30.0 + 1e-9);
        // a blocked goal node: no route
        g.blocks().clear();
        g.blocks().blockNode(to, 100.0);
        assertEquals(Double.POSITIVE_INFINITY, g.route(from, to, 0.0, false), 0.0);
        assertEquals(0, g.pathLength());
    }

    @Test
    public void theLegsImageRoundTrips() {
        LegLibrary lib = graph(Alliance.RED).library();
        byte[] image = lib.encode();
        LegLibrary back = LegLibrary.decode(image);
        assertArrayEquals(image, back.encode());
        for (int a = 0; a < LegLibrary.NODES; a++) {
            assertEquals(lib.nodeX(a), back.nodeX(a), 1e-6);
            for (int b = 0; b < LegLibrary.NODES; b++) {
                assertEquals(lib.timeS(a, b, true), back.timeS(a, b, true), 1e-6);
            }
        }
    }

    @Test
    public void blueIsRedMirrored() {
        LegLibrary red = graph(Alliance.RED).library();
        LegLibrary blue = graph(Alliance.BLUE).library();
        for (int a = 0; a < LegLibrary.NODES; a++) {
            for (int b = 0; b < LegLibrary.NODES; b++) {
                assertEquals(red.lengthM(a, b), blue.lengthM(a, b), 1e-3);
            }
        }
    }

    @Test
    public void queriesAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        LegGraph g = graph(Alliance.RED);
        Runnable work = () -> {
            for (int i = 0; i < 200; i++) {
                g.legTimeS(0.4 + 0.01 * i, 0.5, 0.0, 3.2, 1.8 + 0.001 * i, 1.0, i % 2 == 0);
                g.route(i % LegLibrary.NODES, (i * 7 + 3) % LegLibrary.NODES, i, false);
            }
        };
        work.run();
        long[] windows = new long[6];
        long best = meter.steadyState(work, 6, windows);
        System.out.println("LEG-ZERO-ALLOC windows " + Arrays.toString(windows));
        assertEquals(0L, best);
    }

    /** DriveToPose as the drive step: starts on the first RUNNING loop, reports the time to done. */
    static final class LegDrive implements DriveStep {
        private final DriveToPose pose;
        private final double[] wheels = new double[4];
        private double gx;
        private double gy;
        private double gh;
        private double power;
        private boolean started;
        private double t0 = Double.NaN;
        private double elapsed = Double.NaN;

        LegDrive(DriveToPose pose) {
            this.pose = pose;
        }

        void goal(double x, double y, double h, double powerScale) {
            gx = x;
            gy = y;
            gh = h;
            power = powerScale;
        }

        boolean finished() {
            return !Double.isNaN(elapsed);
        }

        double elapsedS() {
            return elapsed;
        }

        @Override
        public void step(Inputs in, RobotState s, LoopContext ctx, DriveOutputs out) {
            if (s.matchPhase != MatchInputs.Phase.RUNNING || finished()) {
                out.zero();
                return;
            }
            if (!started) {
                pose.setGoal(gx, gy, gh, Double.NaN, 0.0, 0.03, 0.05, 15.0, power);
                started = true;
                t0 = ctx.tS;
            }
            pose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, 0.0, ctx.dtS);
            if (pose.done() || pose.timedOut()) {
                elapsed = pose.timedOut() ? Double.POSITIVE_INFINITY : ctx.tS - t0;
                out.zero();
                return;
            }
            MecanumMath.wheels(pose.forward(), pose.left(), pose.turn(), wheels);
            out.setAll(wheels[0], wheels[1], wheels[2], wheels[3], DriveOutputs.Source.ASSIST);
        }
    }
}
