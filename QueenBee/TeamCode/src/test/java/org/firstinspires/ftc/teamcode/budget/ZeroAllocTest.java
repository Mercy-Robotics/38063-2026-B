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
import org.junit.Test;

/**
 * TEST-PLAN.md 3.6 {@code ZeroAllocTest} in match mode (M1-PLAN.md 1 and 6.2): the loop allocates nothing on the OpMode
 * thread, measured the template's way (ThreadMXBean by reflection, {@link AllocMeter}): 2,000 warm-up loops, then
 * 10,000-loop windows, the first window that allocates nothing counts (the desktop JIT can allocate while it compiles
 * during the first windows; LOG-G6).
 * <ul>
 *   <li><b>Queen Bee code: 0 bytes.</b> The {@code idle} scenario in match mode: competition mode on (the
 *       {@code MATCH_LOCK} semantics of README A13), the input log recording every loop into its ring with its viewer
 *       entries (pose, predicted arc, phase, Driver Station booleans; the writer pumped on the same thread, sink
 *       discarding), the publisher, sticks drive, and the whole 17-step loop on the sim's
 *       parts.</li>
 *   <li><b>Pedro: its allowance.</b> Pedro 3.0.1 allocates on every {@code update(dt)} and every path start
 *       (docs/m1/PEDRO-SPIKE.md), so the {@code drive-square} scenario (laps of the square, the M1 form of
 *       {@code auto-path-follow}) is held to {@code budget/pedro-alloc.json}: bytes per driving loop and bytes per path
 *       start. The file is a ratchet: a run above it fails; a run well below it prints the lower numbers to write in.
 *       The Queen Bee lines inside the drive step ({@code PedroBridge}, {@code LegEnd}, the shims) sit inside this
 *       allowance; the idle case covers every other Queen Bee line.</li>
 *   <li><b>Kinetic: its allowance.</b> {@code KineticPortLive} in competition mode (every call returns at Kinetic's own
 *       check) is held to {@code budget/kinetic-alloc.json} (0 bytes).</li>
 * </ul>
 */
public class ZeroAllocTest {
    static final int WARM_UP = 2000;
    static final int WINDOW = 10000;
    static final int MAX_WINDOWS = 4;
    static final String PEDRO_FILE = "budget/pedro-alloc.json";
    static final String KINETIC_FILE = "budget/kinetic-alloc.json";

    /** A match-mode run: the sim robot with the input log on, competition mode on. */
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

        void loops(int n) {
            for (int i = 0; i < n; i++) {
                loop();
            }
        }
    }

    @Test
    public void idleInMatchModeAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        SimKineticPort kinetic = new SimKineticPort();
        Rig rig = new Rig(new RobotHooks(), kinetic, new SimWorld.Options().seed(7));
        rig.loops(20);
        rig.runner.phase(MatchInputs.Phase.RUNNING);
        rig.loops(WARM_UP);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> rig.loops(WINDOW), MAX_WINDOWS, windows);
        System.out.println("ZERO-ALLOC idle: windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertTrue("competition mode is on", kinetic.isCompetitionMode());
        assertEquals("the log recorded every loop", 0, rig.log.framesDropped());
        assertTrue(rig.discarded > 0);
        assertEquals("Queen Bee bytes per " + WINDOW + " idle loops in match mode (windows " + Arrays.toString(windows)
                + ")", 0, best);
    }

    /**
     * M4: the shot step solving and gating every loop (the {@code shotStill} spot, our HIVE's state known, so the target
     * is armed) allocates nothing either, with the committed surfaces and the solution and gate records logged.
     */
    @Test
    public void shotSolveInMatchModeAllocatesNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        SimKineticPort kinetic = new SimKineticPort();
        double x = FieldConfig.HIVE_RED_CENTER_X_M;
        double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - BudgetHarness.SHOT_RANGE_M;
        Rig rig = new Rig(new RobotHooks(), kinetic, new SimWorld.Options().seed(12).start(x, y, 0.5 * Math.PI));
        rig.runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
        rig.loops(20);
        rig.runner.phase(MatchInputs.Phase.RUNNING);
        rig.loops(WARM_UP);
        assertTrue("the target is armed", rig.runner.robot.shotStep().inputs().target.valid);
        long[] windows = new long[MAX_WINDOWS];
        long best = meter.steadyState(() -> rig.loops(WINDOW), MAX_WINDOWS, windows);
        System.out.println("ZERO-ALLOC shot: windows " + Arrays.toString(windows) + " bytes per " + WINDOW + " loops");
        assertEquals("the log recorded every loop", 0, rig.log.framesDropped());
        assertEquals("Queen Bee bytes per " + WINDOW + " shot loops in match mode (windows " + Arrays.toString(windows)
                + ")", 0, best);
    }

    @Test
    public void driveSquareStaysInsideThePedroAllowance() throws Exception {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        SimKineticPort kinetic = new SimKineticPort();
        SquareRoute route = new SquareRoute(kinetic, true);
        Rig rig = new Rig(new RobotHooks().withDrive(route), kinetic,
                new SimWorld.Options().seed(11).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0));
        rig.loops(20);
        rig.runner.phase(MatchInputs.Phase.RUNNING);
        rig.loops(WARM_UP);
        long[] starts = new long[1];
        long[] windows = new long[MAX_WINDOWS];
        long[] startsPerWindow = new long[MAX_WINDOWS];
        long best = Long.MAX_VALUE;
        long bestStarts = 0;
        for (int w = 0; w < MAX_WINDOWS; w++) {
            starts[0] = route.legsStarted();
            long b = meter.measure(() -> rig.loops(WINDOW));
            windows[w] = b;
            startsPerWindow[w] = route.legsStarted() - starts[0];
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
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        KineticPort k = new KineticPortLive();
        boolean was = k.isCompetitionMode();
        k.competitionMode(true);
        try {
            Inputs in = new Inputs();
            // step 15's estimator publish too (M3 review m5): in competition mode the live port sends nothing (R704)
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

    /** Reads numeric keys from a small JSON allowance file under the test resources. */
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
