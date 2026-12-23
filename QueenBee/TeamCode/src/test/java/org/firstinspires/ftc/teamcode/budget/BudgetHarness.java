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
 * Times {@code Robot.update()} on the sim parts with the real clock, per section. The sim's own timing is IDEAL and the
 * plants advance before {@code update()}, so the sections hold the robot's compute plus the sim IOs' bookkeeping, never
 * physics. {@code shotStill} and {@code shotMoving} have the HIVE state known, so the shot step solves every loop.
 */
public final class BudgetHarness {
    /** JIT warm-up loops before timing. */
    public static final int WARM_UP = 2000;
    public static final int TIMED = 10000;
    /** Under {@code TeamCode/}. */
    public static final String REPORT = "build/reports/budget.md";
    public static final String[] SCENARIOS = {"idle", "driveQuiet", "driveSquare", "shotStill", "shotMoving"};
    /** In front of the CELL (m). */
    static final double SHOT_RANGE_M = 1.1;
    /** Loops per driveQuiet run before it starts again (the serpentine takes about 1,100). */
    static final int QUIET_RUN_MAX = 1500;

    private static final LoopSection[] SECTIONS = LoopSection.values();

    private BudgetHarness() {
    }

    /** One scenario's timed loops. */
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

    public static Run run(String scenario) {
        Source src = new Source(scenario);
        for (int i = 0; i < WARM_UP; i++) {
            src.loop();
        }
        Run out = new Run(scenario, TIMED);
        for (int i = 0; i < TIMED; i++) {
            LoopTimer t = src.loop();
            for (LoopSection s : SECTIONS) {
                out.ns[s.ordinal()][i] = t.sectionNs(s);
            }
        }
        return out;
    }

    /**
     * {p50, p95} ns of {@code timed}, each call after an untimed {@code prepare}: the pass with the lowest p95, so a machine
     * busy during one pass does not fail a gate, while a real regression is slow in every pass.
     */
    public static long[] bestPass(Runnable prepare, Runnable timed, int loops, int passes) {
        long[] best = {Long.MAX_VALUE, Long.MAX_VALUE};
        long[] ns = new long[loops];
        for (int pass = 0; pass < passes; pass++) {
            for (int k = 0; k < loops; k++) {
                prepare.run();
                long t0 = System.nanoTime();
                timed.run();
                ns[k] = System.nanoTime() - t0;
            }
            Arrays.sort(ns);
            long p95 = ns[(int) (loops * 0.95)];
            if (p95 < best[1]) {
                best[0] = ns[loops / 2];
                best[1] = p95;
            }
        }
        return best;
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

    /** A scenario's runner; driveQuiet starts a fresh serpentine whenever the last one ends. */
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
                case "driveSquare":
                    runner = square(kinetic, 11);
                    break;
                case "shotStill": {
                    double x = FieldConfig.HIVE_RED_CENTER_X_M;
                    double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - SHOT_RANGE_M;
                    runner = Scenarios.idle(options(12).start(x, y, 0.5 * Math.PI), SimTiming.Mode.IDEAL, kinetic);
                    runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
                    break;
                }
                case "shotMoving":
                    runner = square(kinetic, 13);
                    runner.robot.localization().hives().assume(TagMap.HIVE_RED, true);
                    break;
                default:
                    throw new IllegalArgumentException("unknown scenario " + scenario);
            }
        }

        /** Laps of the 1.2 m square in TeleOp. */
        private MatchRunner square(SimKineticPort kinetic, long seed) {
            MatchRunner r = new MatchRunner(options(seed).start(Scenarios.SQUARE_X0, Scenarios.SQUARE_Y0, 0.0),
                    SimTiming.Mode.IDEAL, kinetic, new RobotHooks().withDrive(new SquareRoute(kinetic, true)));
            r.kind(MatchInputs.Kind.TELEOP);
            r.loops(20);
            r.phase(MatchInputs.Phase.RUNNING);
            return r;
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
