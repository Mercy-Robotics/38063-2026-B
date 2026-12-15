package org.firstinspires.ftc.teamcode.budget;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.SquareRoute;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Locale;

/**
 * The timing harness of TEST-PLAN.md 3.2: runs {@code Robot.update()} on {@code SimParts} in a fixed scenario with the
 * real clock in {@link LoopTimer} ({@link SimWorld.Options#loopTimerNanos}, the robot's {@link MonotonicClock}),
 * {@value #WARM_UP} warm-up loops, then {@value #TIMED} timed loops, and keeps each loop's per-section nanoseconds.
 * The sim's own timing is IDEAL, so every transaction is free and the plants are advanced before {@code update()}: the
 * sections hold the robot's compute plus the sim IOs' bookkeeping, never physics sub-steps.
 *
 * <p>Scenarios (M2-PLAN.md G16, the M1 ones): {@code idle} (TeleOp RUNNING, still), {@code driveQuiet} (the Pedro
 * serpentine, started again whenever it ends), and {@code driveSquare} (laps of the 1.2 m square). Kinetic runs in
 * competition mode (the match column of TEST-PLAN.md 3.3). M4 adds two shot scenarios: {@code shotStill} (TeleOp
 * RUNNING, still, 1.1 m in front of our up CELL with the HIVE state known, so step 8 solves and gates every loop) and
 * {@code shotMoving} (the square laps with the HIVE state known: the solver tracks a moving robot, warm and cold, in and
 * out of range). The other busy scenarios of TEST-PLAN.md 3.2 need M5 and M6.
 * Times are diagnostics: nothing here is a decision input (TEST-PLAN.md 14 item 5).
 */
public final class BudgetHarness {
    /** Warm-up loops (JIT) before timing. */
    public static final int WARM_UP = 2000;
    /** Timed loops. */
    public static final int TIMED = 10000;
    /** The report file, under {@code TeamCode/}. */
    public static final String REPORT = "build/reports/budget.md";
    /** The scenarios that exist in M1 and M2 (G16). */
    public static final String[] SCENARIOS = {"idle", "driveQuiet", "driveSquare", "shotStill", "shotMoving"};
    /** The shot scenarios' range in front of the CELL (m) [est]. */
    static final double SHOT_RANGE_M = 1.1;
    /** Loops per driveQuiet run before it starts again (the serpentine takes about 1,100 loops) [est]. */
    static final int QUIET_RUN_MAX = 1500;

    private static final LoopSection[] SECTIONS = LoopSection.values();

    private BudgetHarness() {
    }

    /** One scenario's timed loops: per section, per loop, ns. */
    public static final class Run {
        public final String scenario;
        public final int loops;
        /** {@code ns[section][loop]}. */
        public final long[][] ns;

        Run(String scenario, int loops) {
            this.scenario = scenario;
            this.loops = loops;
            this.ns = new long[SECTIONS.length][loops];
        }

        /** Per-loop sums of a group of sections, ns. */
        public long[] sum(LoopSection... group) {
            long[] out = new long[loops];
            for (LoopSection s : group) {
                long[] v = ns[s.ordinal()];
                for (int i = 0; i < loops; i++) {
                    out[i] += v[i];
                }
            }
            return out;
        }
    }

    /** Percentiles of per-loop ns (nearest rank): p50, p95, p99, max. */
    public static long[] percentiles(long[] perLoopNs) {
        long[] s = perLoopNs.clone();
        Arrays.sort(s);
        return new long[]{rank(s, 0.50), rank(s, 0.95), rank(s, 0.99), s.length == 0 ? 0 : s[s.length - 1]};
    }

    private static long rank(long[] sorted, double p) {
        if (sorted.length == 0) {
            return 0;
        }
        int r = (int) Math.ceil(p * sorted.length);
        return sorted[Math.max(0, Math.min(sorted.length - 1, r - 1))];
    }

    /** Runs a scenario with the default loop counts. */
    public static Run run(String scenario) {
        return run(scenario, WARM_UP, TIMED);
    }

    /** Runs a scenario: {@code warmUp} loops, then {@code timed} loops recorded. */
    public static Run run(String scenario, int warmUp, int timed) {
        Source src = new Source(scenario);
        for (int i = 0; i < warmUp; i++) {
            src.loop();
        }
        Run out = new Run(scenario, timed);
        for (int i = 0; i < timed; i++) {
            LoopTimer t = src.loop();
            for (LoopSection s : SECTIONS) {
                out.ns[s.ordinal()][i] = t.sectionNs(s);
            }
        }
        return out;
    }

    /** Writes the report to {@code TeamCode/build/reports/budget.md}; returns the file. */
    public static File writeReport(String markdown) throws IOException {
        File f = new File(new File(SimFiles.projectRoot(), "TeamCode"), REPORT);
        f.getParentFile().mkdirs();
        Files.write(f.toPath(), markdown.getBytes(StandardCharsets.UTF_8));
        return f;
    }

    /** Microseconds with one decimal. */
    public static String us(long ns) {
        return String.format(Locale.ROOT, "%.1f", ns / 1000.0);
    }

    /** A scenario's runner(s): driveQuiet starts a fresh serpentine whenever the last one ends. */
    private static final class Source {
        private final String scenario;
        private MatchRunner runner;
        private Scenarios.PedroRun pedro;
        private int runLoops;

        Source(String scenario) {
            this.scenario = scenario;
            start();
        }

        private SimWorld.Options options(long seed) {
            return new SimWorld.Options().seed(seed).loopTimerNanos(MonotonicClock.INSTANCE);
        }

        private void start() {
            SimKineticPort kinetic = new SimKineticPort();
            kinetic.competitionMode(true);
            runLoops = 0;
            switch (scenario) {
                case "idle":
                    runner = Scenarios.idle(options(7), SimTiming.Mode.IDEAL, kinetic);
                    break;
                case "driveQuiet":
                    pedro = Scenarios.driveQuiet(options(8), SimTiming.Mode.IDEAL, kinetic);
                    runner = pedro.runner;
                    break;
                case "driveSquare": {
                    SquareRoute route = new SquareRoute(kinetic, true);
                    runner = new MatchRunner(options(11).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0),
                            SimTiming.Mode.IDEAL, kinetic, new RobotHooks().withDrive(route));
                    runner.kind(MatchInputs.Kind.TELEOP);
                    runner.loops(20);
                    runner.phase(MatchInputs.Phase.RUNNING);
                    break;
                }
                case "shotStill": {
                    double x = FieldConfig.HIVE_RED_CENTER_X_M;
                    double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - SHOT_RANGE_M;
                    runner = Scenarios.idle(options(12).start(x, y, 0.5 * Math.PI), SimTiming.Mode.IDEAL, kinetic);
                    runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
                    break;
                }
                case "shotMoving": {
                    SquareRoute route = new SquareRoute(kinetic, true);
                    runner = new MatchRunner(options(13).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0),
                            SimTiming.Mode.IDEAL, kinetic, new RobotHooks().withDrive(route));
                    runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
                    runner.kind(MatchInputs.Kind.TELEOP);
                    runner.loops(20);
                    runner.phase(MatchInputs.Phase.RUNNING);
                    break;
                }
                default:
                    throw new IllegalArgumentException("unknown scenario " + scenario);
            }
        }

        LoopTimer loop() {
            if (pedro != null && runLoops > 50 && (runLoops >= QUIET_RUN_MAX || (!pedro.bridge.pending()
                    && (pedro.bridge.legState() == LegEnd.State.ARRIVED
                    || pedro.bridge.legState() == LegEnd.State.TIMED_OUT)))) {
                start();
            }
            runner.loop();
            runLoops++;
            return runner.robot.loopTimer();
        }
    }
}
