package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * The truth stays apart (ARCHITECTURE.md 19, M1-PLAN.md 5.3): no team main class names the {@code sim} package or the
 * truth topic, and the sim publishes the true pose every loop as {@code Field/Truth} (frame {@code pedro}, no role)
 * and hands it to the optional truth sink.
 */
public class SimTruthIsolationTest {
    @Test
    public void noMainClassReferencesTheSimOrTheTruth() {
        List<String> bad = new ArrayList<>();
        for (File f : SimFiles.javaFiles(SimFiles.teamMainDir())) {
            String src = SimFiles.read(f);
            String code = SimFiles.code(src);
            if (code.contains("org.firstinspires.ftc.teamcode.sim") || code.contains("SimWorld")
                    || code.contains("SimChassis") || code.contains("MatchRunner")) {
                bad.add(f.getName() + " references the sim");
            }
            String path = f.getPath().replace('\\', '/');
            boolean topics = path.endsWith("config/Topics.java");
            // The log is the truth's only sink (MatchRunner.truthSink -> InputLog, M1-PLAN.md 5.3, 6.2) and replay
            // parses it back for FieldTruthEntryTest; neither feeds a decision.
            boolean logChannel = path.contains("/teamcode/logging/") || path.contains("/teamcode/io/replay/");
            if (!topics && !logChannel &&(code.contains("\"Field/Truth\"") || code.contains("FIELD_TRUTH"))) {
                bad.add(f.getName() + " names the truth topic (only config/Topics defines it)");
            }
        }
        assertEquals(new ArrayList<String>(), bad);
    }

    @Test
    public void truthIsPublishedEveryLoopInThePedroFrame() {
        SimKineticPort k = new SimKineticPort();
        MatchRunner r = Scenarios.idle(new SimWorld.Options().seed(9).start(1.2, 0.7, 0.4), SimTiming.Mode.CHARGED, k);
        long[] sinkCalls = {0};
        double[] last = new double[3];
        r.truthSink((nowNs, x, y, h, vx, vy, w) -> {
            sinkCalls[0]++;
            last[0] = x;
            last[1] = y;
            last[2] = h;
        });
        long before = k.truthPoses;
        r.loops(50);
        assertEquals("Field/Truth once per loop", r.loopCount(), k.truthPoses);
        assertEquals("the sink sees every loop", 50, sinkCalls[0]);
        assertTrue(before > 0);
        assertEquals("pedro", MatchRunner.TRUTH_FRAME);
        assertEquals("Field/Truth", MatchRunner.TRUTH_TOPIC);
        assertEquals(1.2, k.lastTruthX, 0.01);
        assertEquals(0.7, k.lastTruthY, 0.01);
        assertEquals(0.4, k.lastTruthHeading, 0.01);
        assertEquals(k.lastTruthX, last[0], 0.0);
        assertEquals(k.lastTruthY, last[1], 0.0);
        assertEquals(k.lastTruthHeading, last[2], 0.0);
    }
}
