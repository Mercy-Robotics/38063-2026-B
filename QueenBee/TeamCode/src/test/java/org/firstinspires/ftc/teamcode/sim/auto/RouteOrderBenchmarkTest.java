package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.junit.Test;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/**
 * The record shape against its two re-orders and Mode 1 (AUTO-ROUTES.md 4), with the planner's G409 spill fall
 * keep-out off (drive through, as the record robot did) and on (moves into it wait out the fall window). Same start
 * (GL), partner P6, the same seeds per row. Report-first: it prints the table and writes it to
 * {@code build/reports/auto-route-orders.txt}. Hard lines: no G402, G407, or G417 anywhere; with the keep-out on, no
 * G409 from any stop-and-shoot script; with oracle shots and the shovel v2 pull, every script reaches 3 TIPs with the
 * keep-out off.
 */
public class RouteOrderBenchmarkTest {
    static final int SEEDS = 20;
    static final double[] PULLS = {2.5, 3.1};
    static final double[] RATES = {0.85, 0.95, 1.0};
    static final String[] ROWS = {TaskScripts.THREE_TIP_WALL_SWEEP, TaskScripts.THREE_TIP_GARDEN_FIRST,
            TaskScripts.THREE_TIP_PARTNER_FIRST, null};

    static final class Stats {
        double meanPts;
        double p3;
        double meanParkS;
        double maxParkS;
        int unparked;
        int g409;
        double meanWaitS;
        int fouls;
    }

    static Stats run(String id, boolean keepOut, double rate, double pullS) {
        TaskScript script = id == null ? null : TaskScripts.byId(id);
        boolean oracle = rate >= 1.0;
        Stats st = new Stats();
        double sum = 0.0;
        double park = 0.0;
        int parked = 0;
        int three = 0;
        double wait = 0.0;
        for (int seed = 1; seed <= SEEDS; seed++) {
            AutoMatchSim.Options o = new AutoMatchSim.Options();
            o.seed = seed;
            o.hit = rate;
            o.oracle = oracle;
            o.mode = id == null ? AutoDirector.MODE_PLANNER : AutoDirector.MODE_SCRIPT;
            o.script = script;
            o.pullS = pullS;
            o.spillKeepOut = keepOut;
            AutoMatchSim.Result r = new AutoMatchSim(o).run();
            sum += r.alliancePts;
            if (r.autoTips >= 3) {
                three++;
            }
            if (!r.parked || Double.isNaN(r.parkS)) {
                st.unparked++;
            } else {
                parked++;
                park += r.parkS;
                st.maxParkS = Math.max(st.maxParkS, r.parkS);
            }
            st.g409 += r.g409;
            wait += r.fallWaitS;
            st.fouls += r.g402 + r.g407 + r.g417;
        }
        st.meanPts = sum / SEEDS;
        st.p3 = three / (double) SEEDS;
        st.meanParkS = parked > 0 ? park / parked : Double.NaN;
        st.meanWaitS = wait / SEEDS;
        return st;
    }

    static String name(String id) {
        if (id == null) {
            return "Mode 1 (planner)";
        }
        switch (id) {
            case TaskScripts.THREE_TIP_WALL_SWEEP:
                return "record (wall sweep)";
            case TaskScripts.THREE_TIP_GARDEN_FIRST:
                return "G>FR>PR>FW";
            default:
                return "PR>FR>FW>G (user)";
        }
    }

    @Test
    public void reordersAgainstTheRecordShapeWithTheFallKeepOutOffAndOn() throws IOException {
        StringBuilder rep = new StringBuilder();
        rep.append("Route orders (alliance AUTO points incl. the P6 partner's 8; ").append(SEEDS)
                .append(" seeds; hit 1.00 = oracle)\n");
        rep.append(String.format("%-20s %-4s %5s %5s %7s %6s %10s %9s %7s %6s %7s%n", "route", "G409", "pull", "hit",
                "points", "P3", "park mean", "park max", "unpark", "G409", "wait s"));
        Stats[][][][] all = new Stats[ROWS.length][2][PULLS.length][RATES.length];
        for (int ri = 0; ri < ROWS.length; ri++) {
            for (int k = 0; k < 2; k++) {
                for (int pi = 0; pi < PULLS.length; pi++) {
                    for (int hi = 0; hi < RATES.length; hi++) {
                        Stats s = run(ROWS[ri], k == 1, RATES[hi], PULLS[pi]);
                        all[ri][k][pi][hi] = s;
                        rep.append(String.format("%-20s %-4s %5.1f %5.2f %7.1f %6.2f %10.1f %9.1f %7d %6d %7.2f%n",
                                name(ROWS[ri]), k == 1 ? "on" : "off", PULLS[pi], RATES[hi], s.meanPts, s.p3,
                                s.meanParkS, s.maxParkS, s.unparked, s.g409, s.meanWaitS));
                    }
                }
            }
        }
        rep.append("\nTimelines (seed 1, oracle, pull 2.5 s, keep-out on):\n");
        for (String id : ROWS) {
            rep.append(name(id)).append(":\n").append(timeline(id, true, 1.0, 2.5));
        }
        System.out.println(rep);
        File dir = new File("build/reports");
        if (dir.isDirectory() || dir.mkdirs()) {
            try (FileWriter w = new FileWriter(new File(dir, "auto-route-orders.txt"))) {
                w.write(rep.toString());
            }
        }
        for (int ri = 0; ri < ROWS.length; ri++) {
            for (int k = 0; k < 2; k++) {
                for (int pi = 0; pi < PULLS.length; pi++) {
                    for (int hi = 0; hi < RATES.length; hi++) {
                        Stats s = all[ri][k][pi][hi];
                        String at = name(ROWS[ri]) + (k == 1 ? " on" : " off") + " pull " + PULLS[pi] + " hit "
                                + RATES[hi];
                        assertEquals("G402, G407, G417: " + at, 0, s.fouls);
                        if (k == 1 && ROWS[ri] != null) {
                            assertEquals("G409 with the keep-out on: " + at, 0, s.g409);
                        }
                    }
                }
            }
        }
        for (int ri = 0; ri < ROWS.length - 1; ri++) {
            assertEquals("oracle, pull 2.5, keep-out off: 3 TIPs on every seed: " + name(ROWS[ri]), 1.0,
                    all[ri][0][0][RATES.length - 1].p3, 1e-9);
        }
        assertTrue(rep.length() > 0);
    }

    static String timeline(String id, boolean keepOut, double rate, double pullS) {
        AutoMatchSim.Options o = new AutoMatchSim.Options();
        o.seed = 1;
        o.hit = rate;
        o.oracle = rate >= 1.0;
        o.mode = id == null ? AutoDirector.MODE_PLANNER : AutoDirector.MODE_SCRIPT;
        o.script = id == null ? null : TaskScripts.byId(id);
        o.pullS = pullS;
        o.spillKeepOut = keepOut;
        o.timeline = true;
        AutoMatchSim.Result r = new AutoMatchSim(o).run();
        StringBuilder b = new StringBuilder();
        for (String line : r.timeline) {
            b.append("  ").append(line).append('\n');
        }
        b.append(String.format("  => %d alliance pts, %d AUTO TIPs (%d late), PARK %s at %.1f s, G409 %d, held %d "
                + "times for %.2f s%n", r.alliancePts, r.autoTips, r.lateTips, r.parked, r.parkS, r.g409, r.fallHolds,
                r.fallWaitS));
        return b.toString();
    }
}
