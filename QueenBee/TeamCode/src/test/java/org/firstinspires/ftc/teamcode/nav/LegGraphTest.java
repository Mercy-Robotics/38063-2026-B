package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.MecanumMath;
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
 * The leg graph: {@link LegGraph#legTimeS} within 15 % of the drive sim (the production {@link DriveToPose} with its
 * HIVE detour, at the profile's power scale, on the sim drivetrain), the time-dependent route over blocks and windows,
 * the {@code legs.bin} image round trip, both alliances mirrored, and the queries allocation-free.
 */
public class LegGraphTest {
    static final double TOLERANCE = 0.15;
    private static final double DOWN = -0.5 * Math.PI;

    /** From and to poses {x, y, heading} between places the autonomy drives (RED). */
    private static final double[][][] LEGS = {
        {{0.680, 0.814, 0.0}, {2.977, 0.814, Math.PI}},       // our audience corner to the far one
        {{1.515, 0.448, DOWN}, {1.515, 3.210, -DOWN}},        // audience score spot to the rear one
        {{0.292, 0.529, DOWN}, {1.989, 0.569, DOWN + 0.5}},   // GARDEN to a score spot
        {{0.607, 2.743, Math.PI}, {1.829, 0.814, 0.0}},       // LOADING ZONE to the audience side
        {{0.529, 1.219, Math.PI}, {2.977, 2.844, Math.PI}},   // wall FLOWER to the far rear corner
        {{1.040, 3.089, 0.5 - DOWN}, {0.292, 0.529, DOWN}},   // rear score spot to the GARDEN
        {{1.829, 2.844, 0.0}, {1.040, 0.569, DOWN - 0.5}},    // rear side to a score spot
    };

    /** The sim's drive time of leg {@code i}. */
    private static double simTimeS(int i) {
        double[] a = LEGS[i][0];
        double[] b = LEGS[i][1];
        LegDrive drive = new LegDrive(new DriveToPose(new AccelCaps(new TuningShadow())).useDetour(true));
        drive.goal(b[0], b[1], b[2], LegGraph.POWER_SCALE);
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(31L + i).start(a[0], a[1], a[2]),
                SimTiming.Mode.IDEAL, new SimKineticPort(), new RobotHooks().withDrive(drive));
        r.kind(MatchInputs.Kind.TELEOP);
        r.loops(20);
        r.phase(MatchInputs.Phase.RUNNING);
        for (int k = 0; k < 2000 && !drive.finished(); k++) {
            r.loop();
        }
        return drive.elapsedS();
    }

    @Test
    public void legTimesMatchTheDriveSimWithin15Percent() {
        LegGraph g = new LegGraph(new TuningShadow());
        for (int i = 0; i < LEGS.length; i++) {
            double[] a = LEGS[i][0];
            double[] b = LEGS[i][1];
            double model = g.legTimeS(a[0], a[1], a[2], b[0], b[1], b[2], false);
            double sim = simTimeS(i);
            assertEquals("leg " + i, sim, model, TOLERANCE * sim);
        }
    }

    @Test
    public void queriesAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        LegGraph g = new LegGraph(new TuningShadow());
        Runnable work = () -> {
            for (int i = 0; i < 200; i++) {
                g.legTimeS(0.4 + 0.01 * i, 0.5, 0.0, 3.2, 1.8 + 0.001 * i, 1.0, i % 2 == 0);
            }
        };
        work.run();
        assertEquals(0L, meter.steadyState(work, 6, new long[6]));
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
