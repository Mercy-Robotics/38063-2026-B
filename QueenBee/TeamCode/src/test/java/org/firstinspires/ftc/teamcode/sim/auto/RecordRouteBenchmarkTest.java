package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.plan.AutoDirector;
import org.firstinspires.ftc.teamcode.auto.plan.TaskScript;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.junit.Test;

/**
 * The world-record AUTO shape as a benchmark (AUTONOMY.md 12.1): the scripted Queen Bee version (Mode 2,
 * {@link TaskScripts#THREE_TIP_WALL_SWEEP}, a generic name) against Mode 1 (the planner, preset P6 DONOR), on the same
 * start and the same 50 seeds, at shot hit rates 0.85, 0.95, and 0.98 and with oracle shots, scored by
 * {@link AutoReferee}. Pass lines: Mode 1's mean alliance AUTO points at least the script's minus 1 at every rate;
 * Mode 1 parked by 30.0 s on every seed; with oracle shots and a pull of 2.5 s both reach 3 TIPs; no G402, G407, or
 * G417. The report (stdout) prints the table and one timeline per mode next to the record's times.
 */
public class RecordRouteBenchmarkTest {
    static final int SEEDS = 50;
    static final double PULL_S = 2.5;
    static final double[] RATES = {0.85, 0.95, 0.98};

    @Test
    public void mode1MatchesOrBeatsTheScriptedRecordShape() {
        TaskScript script = TaskScripts.byId(TaskScripts.THREE_TIP_WALL_SWEEP);
        StringBuilder rep = new StringBuilder();
        rep.append("Record-shape benchmark (alliance AUTO points incl. the P6 partner's 8; pull ").append(PULL_S)
                .append(" s; ").append(SEEDS).append(" seeds)\n");
        rep.append(String.format("%-8s %10s %10s %8s %8s %10s %10s%n", "hit", "script", "mode 1", "P3tip S",
                "P3tip M1", "park max", "fallbacks"));
        Stats[] ss = new Stats[RATES.length + 1];
        Stats[] ms = new Stats[RATES.length + 1];
        for (int ri = 0; ri <= RATES.length; ri++) {
            boolean oracle = ri == RATES.length;
            double rate = oracle ? 1.0 : RATES[ri];
            ss[ri] = run(AutoDirector.MODE_SCRIPT, script, rate, oracle);
            ms[ri] = run(AutoDirector.MODE_PLANNER, null, rate, oracle);
            rep.append(String.format("%-8s %10.2f %10.2f %8.2f %8.2f %10.2f %10d%n", oracle ? "oracle" : rate,
                    ss[ri].meanPts, ms[ri].meanPts, ss[ri].p3, ms[ri].p3, ms[ri].maxParkS, ms[ri].fallbacks));
        }
        rep.append("\nRecord times: shoot 0.4-3.9 (TIP 1), GARDEN 3.9-6.0, rear 7.7-9.9, pull 10.1-13.6, shoot 14.1-16.1 "
                + "(TIP 2), wall pull 16.6-20.2, shoot 20.7-23.2, partner row 23.7-25.1, shoot 25.7-28.2, park 28.6-29.6, "
                + "TIP 3 30.9-32.2\n");
        rep.append("\nScripted timeline (seed 1, hit 0.95):\n");
        rep.append(timeline(AutoDirector.MODE_SCRIPT, script, 0.95));
        rep.append("\nMode 1 timeline (seed 1, hit 0.95):\n");
        rep.append(timeline(AutoDirector.MODE_PLANNER, null, 0.95));
        System.out.println(rep);
        for (int ri = 0; ri <= RATES.length; ri++) {
            boolean oracle = ri == RATES.length;
            String rate = oracle ? "oracle" : String.valueOf(RATES[ri]);
            Stats s = ss[ri];
            Stats m = ms[ri];
            assertTrue("Mode 1 " + m.meanPts + " < script " + s.meanPts + " - 1 at " + rate, m.meanPts >= s.meanPts - 1.0);
            assertEquals("Mode 1 unparked seeds at " + rate, 0, m.unparked);
            assertTrue("Mode 1 parked after 30.0 s at " + rate + ": " + m.maxParkS, m.maxParkS <= 30.0);
            assertEquals("Mode 1 fouls at " + rate, 0, m.fouls);
            assertEquals("script fouls at " + rate, 0, s.fouls);
            if (oracle) {
                assertEquals("oracle Mode 1 reaches 3 TIPs on every seed", 1.0, m.p3, 1e-9);
                assertEquals("oracle script reaches 3 TIPs on every seed", 1.0, s.p3, 1e-9);
            }
        }
    }

    static final class Stats {
        double meanPts;
        double p3;
        double maxParkS;
        int unparked;
        int fouls;
        int fallbacks;
    }

    static Stats run(int mode, TaskScript script, double rate, boolean oracle) {
        Stats st = new Stats();
        double sum = 0.0;
        int three = 0;
        for (int seed = 1; seed <= SEEDS; seed++) {
            AutoMatchSim.Options o = new AutoMatchSim.Options();
            o.seed = seed;
            o.hit = rate;
            o.oracle = oracle;
            o.mode = mode;
            o.script = script;
            o.pullS = PULL_S;
            AutoMatchSim.Result r = new AutoMatchSim(o).run();
            sum += r.alliancePts;
            if (r.autoTips >= 3) {
                three++;
            }
            if (!r.parked || Double.isNaN(r.parkS)) {
                st.unparked++;
            } else {
                st.maxParkS = Math.max(st.maxParkS, r.parkS);
            }
            st.fouls += r.g402 + r.g407 + r.g417;
            st.fallbacks += r.fallbacksUsed;
        }
        st.meanPts = sum / SEEDS;
        st.p3 = three / (double) SEEDS;
        return st;
    }

    static String timeline(int mode, TaskScript script, double rate) {
        AutoMatchSim.Options o = new AutoMatchSim.Options();
        o.seed = 1;
        o.hit = rate;
        o.mode = mode;
        o.script = script;
        o.pullS = PULL_S;
        o.timeline = true;
        AutoMatchSim.Result r = new AutoMatchSim(o).run();
        StringBuilder b = new StringBuilder();
        for (String line : r.timeline) {
            b.append("  ").append(line).append('\n');
        }
        b.append(String.format("  => %d alliance pts, %d AUTO TIPs (%d late), LEAVE %s, PARK %s at %.1f s%n",
                r.alliancePts, r.autoTips, r.lateTips, r.left, r.parked, r.parkS));
        return b.toString();
    }
}
