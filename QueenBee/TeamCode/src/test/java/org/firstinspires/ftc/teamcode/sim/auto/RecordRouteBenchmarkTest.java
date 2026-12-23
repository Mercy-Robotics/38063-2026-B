package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.junit.Test;

/** The planner (Mode 1) must match the scripted three-tip AUTO within a point, park in time, and make no foul. */
public class RecordRouteBenchmarkTest {
    static final int SEEDS = 50;
    static final double PULL_S = 2.5;
    static final double[] RATES = {0.85, 0.95, 0.98, 1.0};

    @Test
    public void mode1MatchesOrBeatsTheScriptedRecordShape() {
        String script = TaskScripts.THREE_TIP_WALL_SWEEP;
        StringBuilder rep = new StringBuilder();
        rep.append("Record-shape benchmark (alliance AUTO points incl. the P6 partner's 8; pull ").append(PULL_S)
                .append(" s; ").append(SEEDS).append(" seeds)\n");
        rep.append(String.format("%-8s %10s %10s %8s %8s %10s %10s%n", "hit", "script", "mode 1", "P3tip S",
                "P3tip M1", "park max", "fallbacks"));
        RouteOrderBenchmarkTest.Stats[] ss = new RouteOrderBenchmarkTest.Stats[RATES.length];
        RouteOrderBenchmarkTest.Stats[] ms = new RouteOrderBenchmarkTest.Stats[RATES.length];
        for (int ri = 0; ri < RATES.length; ri++) {
            boolean oracle = RATES[ri] >= 1.0;
            double rate = RATES[ri];
            ss[ri] = RouteOrderBenchmarkTest.run(script, false, rate, PULL_S, SEEDS);
            ms[ri] = RouteOrderBenchmarkTest.run(null, false, rate, PULL_S, SEEDS);
            rep.append(String.format("%-8s %10.2f %10.2f %8.2f %8.2f %10.2f %10d%n", oracle ? "oracle" : rate,
                    ss[ri].meanPts, ms[ri].meanPts, ss[ri].p3, ms[ri].p3, ms[ri].maxParkS, ms[ri].fallbacks));
        }
        rep.append("\nRecord times: shoot 0.4-3.9 (TIP 1), GARDEN 3.9-6.0, rear 7.7-9.9, pull 10.1-13.6, shoot 14.1-16.1 "
                + "(TIP 2), wall pull 16.6-20.2, shoot 20.7-23.2, partner row 23.7-25.1, shoot 25.7-28.2, park 28.6-29.6, "
                + "TIP 3 30.9-32.2\n");
        rep.append("\nScripted timeline (seed 1, hit 0.95):\n");
        rep.append(RouteOrderBenchmarkTest.timeline(script, false, 0.95, PULL_S));
        rep.append("\nMode 1 timeline (seed 1, hit 0.95):\n");
        rep.append(RouteOrderBenchmarkTest.timeline(null, false, 0.95, PULL_S));
        System.out.println(rep);
        for (int ri = 0; ri < RATES.length; ri++) {
            boolean oracle = RATES[ri] >= 1.0;
            String rate = oracle ? "oracle" : String.valueOf(RATES[ri]);
            RouteOrderBenchmarkTest.Stats s = ss[ri];
            RouteOrderBenchmarkTest.Stats m = ms[ri];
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
}
