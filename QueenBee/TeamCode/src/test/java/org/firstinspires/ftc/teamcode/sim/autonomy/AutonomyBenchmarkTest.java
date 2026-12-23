package org.firstinspires.ftc.teamcode.sim.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.function.Consumer;
import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.auto.AutoMatchSim;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Locale;

/**
 * The autonomy benchmark. AUTO: the three-tip script against the planner on the same start; the planner must score at
 * least the script minus 1. TeleOp: the autonomous TeleOp among driving agents for each {@link AutonomySim.Stack}.
 * Prints its tables and writes them to {@code build/reports/autonomy-benchmark.txt}.
 */
public class AutonomyBenchmarkTest {
    static final int AUTO_SEEDS = 20;
    static final int TELEOP_SEEDS = 6;
    static final long FIRST_SEED = 5101L;
    static final double[] RATES = {0.85, 0.95};
    static final double[] PULLS = {2.5, 3.1};
    /** A gap between shots longer than this starts a new volley (s). */
    static final double VOLLEY_GAP_S = 1.5;

    private static final StringBuilder REPORT = new StringBuilder();

    @BeforeClass
    public static void calibrate() {
        SimCalibration.apply();
    }

    @AfterClass
    public static void restore() throws IOException {
        AutonomySim.restore();
        SimCalibration.restore();
        File dir = new File("build/reports");
        dir.mkdirs();
        Files.write(new File(dir, "autonomy-benchmark.txt").toPath(),
                REPORT.toString().getBytes(StandardCharsets.UTF_8));
    }

    private static void out(String s) {
        System.out.println(s);
        REPORT.append(s).append('\n');
    }

    static final class AutoStats {
        double pts;
        double p3;
        double meanPark;
        double maxPark;
        int unparked;
        int fouls;
        int fallbacks;
        double cycle;
        int cycleN;
    }

    /** {@code truth} changes the truth away from the planner's model (null: they agree). */
    static AutoStats auto(int mode, TaskScript script, double rate, boolean oracle, double pullS,
                          Consumer<AutoMatchSim.Options> truth) {
        AutoStats st = new AutoStats();
        int parked = 0;
        for (int seed = 1; seed <= AUTO_SEEDS; seed++) {
            AutoMatchSim.Options o = new AutoMatchSim.Options();
            o.seed = seed;
            o.hit = rate;
            o.oracle = oracle;
            o.mode = mode;
            o.script = script;
            o.pullS = pullS;
            o.timeline = true;
            if (truth != null) {
                truth.accept(o);
            }
            AutoMatchSim.Result r = new AutoMatchSim(o).run();
            st.pts += r.alliancePts;
            st.p3 += r.autoTips >= 3 ? 1 : 0;
            if (r.parked && !Double.isNaN(r.parkS)) {
                parked++;
                st.meanPark += r.parkS;
                st.maxPark = Math.max(st.maxPark, r.parkS);
            } else {
                st.unparked++;
            }
            st.fouls += r.g402 + r.g407 + r.g417;
            st.fallbacks += r.fallbacksUsed;
            double last = Double.NaN;
            for (String line : r.timeline) {
                if (line.length() > 12 && line.charAt(5) == '-' && line.substring(12).startsWith("SHOOT")
                        && !line.contains("replaced") && !line.contains("cut at")) {
                    double end = Double.parseDouble(line.substring(6, 11).trim());
                    if (!Double.isNaN(last)) {
                        st.cycle += end - last;
                        st.cycleN++;
                    }
                    last = end;
                }
            }
        }
        st.pts /= AUTO_SEEDS;
        st.p3 /= AUTO_SEEDS;
        st.meanPark = parked > 0 ? st.meanPark / parked : Double.NaN;
        st.cycle = st.cycleN > 0 ? st.cycle / st.cycleN : Double.NaN;
        return st;
    }

    @Test
    public void autoRecordRouteScriptAgainstPlanner() {
        TaskScript script = TaskScripts.byId(TaskScripts.THREE_TIP_WALL_SWEEP);
        out("AUTO benchmark: record route scripted (Mode 2) vs element-aware planner (Mode 1), same start, P6 donor, "
                + AUTO_SEEDS + " seeds; alliance AUTO points");
        out(String.format(Locale.ROOT, "%-5s %-7s | %7s %7s | %5s %5s | %6s %6s | %6s | %5s %5s | %3s %3s",
                "pull", "hit", "pts S", "pts M1", "3T S", "3T M1", "park S", "park M", "max M1", "cyc S", "cyc M1",
                "fb", "flt"));
        for (double pull : PULLS) {
            for (int ri = 0; ri <= RATES.length; ri++) {
                boolean oracle = ri == RATES.length;
                double rate = oracle ? 1.0 : RATES[ri];
                AutoStats s = auto(AutoDirector.MODE_SCRIPT, script, rate, oracle, pull, null);
                AutoStats m = auto(AutoDirector.MODE_PLANNER, null, rate, oracle, pull, null);
                out(String.format(Locale.ROOT,
                        "%-5.1f %-7s | %7.1f %7.1f | %5.2f %5.2f | %6.1f %6.1f | %6.1f | %5.1f %5.1f | %3d %3d",
                        pull, oracle ? "oracle" : String.valueOf(rate), s.pts, m.pts, s.p3, m.p3, s.meanPark,
                        m.meanPark, m.maxPark, s.cycle, m.cycle, m.fallbacks, s.fouls + m.fouls));
                assertTrue("Mode 1 " + m.pts + " below the script " + s.pts + " - 1 (pull " + pull + ", " + rate + ")",
                        m.pts >= s.pts - 1.0);
                assertEquals("AUTO fouls", 0, s.fouls + m.fouls);
                assertEquals("Mode 1 unparked seeds", 0, m.unparked);
            }
        }
        out("(cyc = mean volley-to-volley time in s; fb = planner fallbacks used; flt = G402/G407/G417)");
    }

    /** Report only: how much of the planner's margin depends on its model being right. */
    @Test
    public void autoPlannerAgainstScriptWithModelMismatch() {
        TaskScript script = TaskScripts.byId(TaskScripts.THREE_TIP_WALL_SWEEP);
        out("AUTO model mismatch: the planner believes hit 0.95, pull 2.5 s, its leg times, and its tip window; the "
                + "truth differs; " + AUTO_SEEDS + " seeds; alliance AUTO points");
        out(String.format(Locale.ROOT, "%-28s | %7s %7s | %5s %5s | %6s %6s | %8s | %3s", "truth", "pts S", "pts M1",
                "3T S", "3T M1", "park M", "max M1", "unparked", "flt"));
        String[] names = {"as believed", "hit 0.85", "pull 3.1 s", "legs x1.15", "tip window +0.6 s", "all four"};
        for (int k = 0; k < names.length; k++) {
            final int c = k;
            Consumer<AutoMatchSim.Options> truth = o -> {
                if (c == 1 || c == 5) {
                    o.truthHit = 0.85;
                }
                if (c == 2 || c == 5) {
                    o.truthPullS = 3.1;
                }
                if (c == 3 || c == 5) {
                    o.legScale = 1.15;
                }
                if (c == 4 || c == 5) {
                    o.truthTipWindowS = PlannerConfig.defaults().hiveTipWindowS
                            + 0.6;
                }
            };
            AutoStats s = auto(AutoDirector.MODE_SCRIPT, script, 0.95, false, 2.5, truth);
            AutoStats m = auto(AutoDirector.MODE_PLANNER, null, 0.95, false, 2.5, truth);
            out(String.format(Locale.ROOT, "%-28s | %7.1f %7.1f | %5.2f %5.2f | %6.1f %6.1f | %3d / %-2d | %3d",
                    names[k], s.pts, m.pts, s.p3, m.p3, m.meanPark, m.maxPark, s.unparked, m.unparked,
                    s.fouls + m.fouls));
            assertTrue("a broken run", !Double.isNaN(s.pts) && !Double.isNaN(m.pts));
        }
        out("(unparked = seeds not parked by 30.0 s, script / Mode 1; flt = G402/G407/G417)");
    }

    static final class TeleStats {
        int pts;
        int made;
        int tips;
        int parked;
        int volleys;
        double cycleSum;
        int cycleN;
        int hive;
        int byUs;
        int pins;
        int contacts;
        int g417;
        int g420;
        int g421;
        long p95Ns;
        long maxNs;
        long fallbacks;
    }

    static TeleStats teleop(AutonomySim.Arena arena, AutonomySim.Stack stack) {
        TeleStats st = new TeleStats();
        long[] p95s = new long[TELEOP_SEEDS];
        for (int i = 0; i < TELEOP_SEEDS; i++) {
            long seed = FIRST_SEED + i;
            StepMeter meter = new StepMeter(null, 40_000);
            AutonomySim.Run a = AutonomySim.autonomous(seed, arena, KineticPort.NONE, meter, true, stack);
            final double[] lastShot = {Double.NaN};
            final int[] lastMade = {0};
            final double[] volleyStart = {Double.NaN};
            a.run.perLoop(() -> {
                int made = a.run.balls.launcher().made;
                if (made > lastMade[0]) {
                    double t = a.run.sinceStartS();
                    if (Double.isNaN(lastShot[0]) || t - lastShot[0] > VOLLEY_GAP_S) {
                        if (!Double.isNaN(volleyStart[0])) {
                            st.cycleSum += t - volleyStart[0];
                            st.cycleN++;
                        }
                        volleyStart[0] = t;
                        st.volleys++;
                    }
                    lastShot[0] = t;
                    lastMade[0] = made;
                }
            });
            a.run.init(Scenarios.TELEOP_INIT_S);
            meter.arm();
            a.run.start();
            a.run.playToEnd();
            AutonomySim.restore();
            Referee ref = a.run.balls.referee();
            st.pts += a.points();
            st.made += a.made();
            st.tips += ref.tips;
            st.parked += ref.parked ? 1 : 0;
            st.hive += a.judge.hiveEpisodes;
            st.byUs += a.judge.contactsByUs;
            st.pins += a.judge.pins;
            st.contacts += a.judge.contacts;
            st.g417 += ref.fouls(Referee.Rule.G417);
            st.g420 += ref.fouls(Referee.Rule.G420);
            st.g421 += ref.fouls(Referee.Rule.G421);
            st.fallbacks += a.autonomy.plannerFallbacks();
            long[] s = Arrays.copyOf(meter.ns, meter.loops);
            Arrays.sort(s);
            p95s[i] = s.length == 0 ? 0L : s[Math.min(s.length - 1, (int) (s.length * 0.95))];
            st.maxNs = Math.max(st.maxNs, s.length == 0 ? 0L : s[s.length - 1]);
            out(String.format(Locale.ROOT, "  %-6s %-14s seed %d: %3d pts, %2d made, %d TIPs, parked %b, %s, G417 %d"
                            + " G420 %d G421 %d", arena, stack, seed, a.points(), a.made(), ref.tips, ref.parked,
                            a.judge,
                    ref.fouls(Referee.Rule.G417), ref.fouls(Referee.Rule.G420), ref.fouls(Referee.Rule.G421)));
        }
        Arrays.sort(p95s);
        st.p95Ns = p95s[TELEOP_SEEDS / 2];
        return st;
    }

    @Test
    public void autonomousTeleOpAmongAgents() {
        out("TeleOp benchmark: autonomous TeleOp, 120 s, alone (NONE) and among driving agents (AGENTS: partner CYCLER, "
                + "opponent CYCLER, opponent DEFENDER), " + TELEOP_SEEDS + " seeds");
        AutonomySim.Arena[] arenas = {AutonomySim.Arena.NONE, AutonomySim.Arena.AGENTS};
        int nStacks = AutonomySim.Stack.values().length;
        TeleStats[] all = new TeleStats[arenas.length * nStacks];
        for (int ai = 0; ai < arenas.length; ai++) {
            for (AutonomySim.Stack stack : AutonomySim.Stack.values()) {
                all[ai * nStacks + stack.ordinal()] = teleop(arenas[ai], stack);
            }
        }
        out(String.format(Locale.ROOT, "%-22s | %6s %5s %5s | %6s %6s | %6s | %4s %4s %4s %4s | %4s %4s %4s | %8s %8s"
                + " | %3s", "arena/stack", "pts", "made", "TIPs", "volley", "cycle", "parked", "hive", "byUs", "pins",
                "cont", "G417", "G420", "G421", "p95 7+10", "max", "fb"));
        for (int i = 0; i < all.length; i++) {
            TeleStats s = all[i];
            out(String.format(Locale.ROOT,
                    "%-22s | %6.1f %5.1f %5.1f | %6.1f %6.1f | %3d/%-2d | %4d %4d %4d %4d | %4d %4d %4d | %6.1fus %6.1fms"
                            + " | %3d",
                    arenas[i / nStacks] + "/" + AutonomySim.Stack.values()[i % nStacks], s.pts / (double) TELEOP_SEEDS,
                    s.made / (double) TELEOP_SEEDS, s.tips / (double) TELEOP_SEEDS,
                    s.volleys / (double) TELEOP_SEEDS, s.cycleN > 0 ? s.cycleSum / s.cycleN : Double.NaN, s.parked,
                    TELEOP_SEEDS, s.hive, s.byUs, s.pins, s.contacts, s.g417, s.g420, s.g421, s.p95Ns / 1e3,
                    s.maxNs / 1e6, s.fallbacks));
        }
        out("(per-match means; cycle = mean s between volley starts; hive/byUs/pins/cont = ContactJudge totals over all "
                + "seeds; p95 7+10 = median over seeds of the laptop p95 of steps 7 plus 10; fb = planner-to-rules "
                + "fallbacks)");
        for (TeleStats s : all) {
            assertTrue("a stack scored nothing in " + TELEOP_SEEDS + " matches", s.pts > 0);
        }
    }
}
