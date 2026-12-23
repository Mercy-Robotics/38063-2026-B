package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.io.File;
import java.util.Arrays;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import com.kinetic.KineticPoseEstimator;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.logging.ByteRing;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.sim.GoldenRuns;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.SquareRoute;

/**
 * The match loop allocates nothing: the whole robot loop on the sim parts, competition mode on, and the input log recording
 * every loop. Pedro and Kinetic allocate inside their own code, so they are held to {@code budget/pedro-alloc.json} and
 * {@code budget/kinetic-alloc.json}; lower those numbers when a run prints that it can.
 */
public class ZeroAllocTest {
    static final int WARM_UP = 2000;
    static final int WINDOW = 10000;
    static final int MAX_WINDOWS = 4;
    static final String PEDRO_FILE = "budget/pedro-alloc.json";
    static final String KINETIC_FILE = "budget/kinetic-alloc.json";

    /** A match-mode run with the input log on. */
    static final class Rig {
        final MatchRunner runner;
        final LogWriterThread writer;
        final InputLog log;
        long discarded;

        Rig(RobotHooks hooks, SimKineticPort kinetic, SimWorld.Options o) {
            LogSchema schema = LogSchema.standard(LogMetadata.World.ROBOT);
            ByteRing ring = new ByteRing(schema.ringBytes());
            writer = new LogWriterThread(ring, new LogWriterThread.Sink() {
                @Override
                public void write(byte[] b, int off, int n) {
                    discarded += n;
                }

                @Override
                public void sync() {
                }

                @Override
                public void close() {
                }
            }, null, () -> 0L, LogWriterThread.DEFAULT_SYNC_PERIOD_S);
            log = new InputLog(schema, LogMetadata.builder().world(LogMetadata.World.ROBOT).mode("alloc").build(), ring,
                    writer, null);
            log.open();
            kinetic.competitionMode(true);
            runner = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks.withRecorder(log));
            log.attachAlerts(runner.robot.alerts());
            log.setPoseSource(GoldenRuns.poseOf(runner.robot.state()));
            log.setPredictedArc(runner.robot.shotStep().solver().arc); // the viewer entries, as on the robot
            runner.kind(MatchInputs.Kind.TELEOP);
        }

        void loop() {
            runner.loop();
            writer.pump();
        }

        void startAndWarmUp() {
            loops(20);
            runner.phase(MatchInputs.Phase.RUNNING);
            loops(WARM_UP);
        }

        void loops(int n) {
            for (int i = 0; i < n; i++) {
                loop();
            }
        }
    }

    @Test
    public void idleInMatchModeAllocatesNothing() {
        AllocMeter meter = meter();
        SimKineticPort kinetic = new SimKineticPort();
        Rig rig = new Rig(new RobotHooks(), kinetic, new SimWorld.Options().seed(7));
        rig.startAndWarmUp();
        assertTrue("competition mode is on", kinetic.isCompetitionMode());
        assertAllocatesNothing(meter, rig, "idle");
    }

    /** The shot step solves and gates every loop. */
    @Test
    public void shotSolveInMatchModeAllocatesNothing() {
        AllocMeter meter = meter();
        SimKineticPort kinetic = new SimKineticPort();
        double x = FieldConfig.HIVE_RED_CENTER_X_M;
        double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - BudgetHarness.SHOT_RANGE_M;
        Rig rig = new Rig(new RobotHooks(), kinetic, new SimWorld.Options().seed(12).start(x, y, 0.5 * Math.PI));
        rig.runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
        rig.startAndWarmUp();
        assertTrue("the target is armed", rig.runner.robot.shotStep().inputs().target.valid);
        assertAllocatesNothing(meter, rig, "shot");
    }

    @Test
    public void driveSquareStaysInsideThePedroAllowance() throws Exception {
        AllocMeter meter = meter();
        SimKineticPort kinetic = new SimKineticPort();
        SquareRoute route = new SquareRoute(kinetic, true);
        Rig rig = new Rig(new RobotHooks().withDrive(route), kinetic,
                new SimWorld.Options().seed(11).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0));
        rig.startAndWarmUp();
        long[] windows = new long[MAX_WINDOWS];
        long[] startsPerWindow = new long[MAX_WINDOWS];
        long best = Long.MAX_VALUE;
        long bestStarts = 0;
        for (int w = 0; w < MAX_WINDOWS; w++) {
            long startsBefore = route.legsStarted();
            long b = meter.measure(() -> rig.loops(WINDOW));
            windows[w] = b;
            startsPerWindow[w] = route.legsStarted() - startsBefore;
            if (b < best) {
                best = b;
                bestStarts = startsPerWindow[w];
            }
        }
        double[] allowance = readAllowance(PEDRO_FILE, "loopBytes", "pathStartBytes");
        double perLoop = best / (double) WINDOW;
        double limit = allowance[0] * WINDOW + allowance[1] * bestStarts;
        System.out.println(String.format(Locale.ROOT,
                "ZERO-ALLOC drive-square: windows %s bytes per %d loops, path starts %s; best %.1f B/loop with %d starts;"
                        + " allowance %.0f B/loop + %.0f B/start", Arrays.toString(windows), WINDOW,
                Arrays.toString(startsPerWindow), perLoop, bestStarts, allowance[0], allowance[1]));
        assertTrue("the square drives lap after lap", bestStarts >= 8);
        assertEquals("the log recorded every loop", 0, rig.log.framesDropped());
        assertTrue(String.format(Locale.ROOT, "drive-square allocated %d bytes in %d loops (%d path starts), over the"
                        + " Pedro allowance of %.0f in %s: find the new allocation, or raise the file with a reason",
                best, WINDOW, bestStarts, limit, PEDRO_FILE), best <= limit);
        if (best < 0.8 * limit) {
            System.out.println("ZERO-ALLOC ratchet: " + PEDRO_FILE + " can come down (measured " + best + " of "
                    + Math.round(limit) + ")");
        }
    }

    @Test
    public void kineticInCompetitionModeStaysInsideItsAllowance() throws Exception {
        AllocMeter meter = meter();
        KineticPort k = new KineticPortLive();
        boolean was = k.isCompetitionMode();
        k.competitionMode(true);
        try {
            Inputs in = new Inputs();
            // step 15's estimator publish too: in competition mode the live port sends nothing (R704)
            KineticPoseEstimator est = new QbLocalizer(new TuningShadow()).estimator();
            Runnable calls = () -> {
                for (int i = 0; i < WINDOW; i++) {
                    k.inputs("Inputs/Drive", in.drive);
                    k.pose("Robot", 1.0, 2.0, 0.5, "pedro");
                    k.estimator(est);
                    k.loop();
                }
            };
            calls.run();
            calls.run();
            long[] windows = new long[MAX_WINDOWS];
            long best = meter.steadyState(calls, MAX_WINDOWS, windows);
            double[] allowance = readAllowance(KINETIC_FILE, "loopBytes");
            System.out.println("ZERO-ALLOC kinetic (competition mode): windows " + Arrays.toString(windows));
            assertTrue("Kinetic bytes per " + WINDOW + " loops: " + best + ", allowance " + allowance[0] + " per loop ("
                    + KINETIC_FILE + ")", best <= allowance[0] * WINDOW);
        } finally {
            k.competitionMode(was);
        }
    }

    private static AllocMeter meter() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        return meter;
    }

    private static void assertAllocatesNothing(AllocMeter meter, Rig rig, String scenario) {
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> rig.loops(WINDOW), MAX_WINDOWS, windows);
        String line = "ZERO-ALLOC " + scenario + ": windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops";
        System.out.println(line);
        assertEquals("the log recorded every loop", 0, rig.log.framesDropped());
        assertTrue(rig.discarded > 0);
        assertEquals(line, 0, best);
    }

    static double[] readAllowance(String file, String... keys) {
        String json = SimFiles.read(new File(SimFiles.testResources(), file));
        double[] out = new double[keys.length];
        for (int i = 0; i < keys.length; i++) {
            Matcher m = Pattern.compile("\"" + keys[i] + "\"\\s*:\\s*([0-9.]+)").matcher(json);
            assertTrue(file + " has " + keys[i], m.find());
            out[i] = Double.parseDouble(m.group(1));
        }
        return out;
    }
}
