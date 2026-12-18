package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 {@code LogSizeTest} for the M1 fields (M1-PLAN.md 6.1): the worst-case loop from {@link LogSchema}
 * (16 tags in view, 16 detections, a full tuning batch, every alert edge, a full mark queue) fits the frame buffer and the
 * ring holds at least 1 s of it; the typical busy loop is under 800 bytes. Shot loops ({@code Shot/Arc3d}) and plan
 * results join the worst case when they exist (M4, M7). The viewer entries (docs/SIM-VIEW.md 6) are in both: the worst
 * case adds the truth, a full predicted arc, and a phase change; the typical loop adds the {@code AScope/Field/Robot}
 * pose every loop.
 */
public class LogSizeTest {
    /** The typical busy loop gate (TEST-PLAN.md 4.18). */
    static final int TYPICAL_GATE_BYTES = 800;

    @Test
    public void worstCaseFitsTheFrameAndTheRingHoldsOneSecond() {
        LogSchema s = LogSchema.standard(LogMetadata.World.SIM);
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.SIM, 0);
        int[] ids = new int[Alerts.CAPACITY - 2];
        for (int k = 0; k < ids.length; k++) {
            ids[k] = m.alerts.register("ALERT_WITH_A_LONG_NAME_" + k, Alerts.Level.WARNING);
        }
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LogSchema.fillWorstCase(in, out);
        in.match.phase = MatchInputs.Phase.RUNNING; // a phase string and both booleans in the same frame
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        ShotArc arc = new ShotArc();
        arc.count = ShotArc.POINTS;
        m.log.setPredictedArc(arc);
        LoopContext ctx = new LoopContext();
        LogFixtures.context(ctx, 0, 0);
        for (int id : ids) {
            m.alerts.raise(id); // only the last EVENT_CAPACITY edges are held, all logged this loop
        }
        m.log.recordInputs(ctx, in);
        for (int k = 0; k < InputLog.MARK_QUEUE; k++) {
            m.log.mark("robot", "a task mark with a label of typical length " + k, "{\"n\":1}");
        }
        m.log.recordPose(1, 2, 3);
        m.log.recordTruth(1, 2, 3);
        m.log.recordOutputs(ctx, out);
        int worst = m.log.lastFrameBytes();
        System.out.println("LogSizeTest: worst-case M1 loop " + worst + " bytes (bound " + s.worstFrameBytes()
                + "), ring " + s.ringBytes() + " bytes = "
                + String.format("%.2f", s.ringBytes() / (worst * LogSchema.DESIGN_LOOP_HZ)) + " s of measured worst case at "
                + LogSchema.DESIGN_LOOP_HZ + " Hz");
        assertTrue("worst case was written, not dropped", m.log.framesWritten() == 1 && m.log.framesDropped() == 0);
        assertTrue("worst case " + worst + " within the bound " + s.worstFrameBytes(), worst <= s.worstFrameBytes());
        assertTrue("ring holds at least 1 s of worst case", s.ringBytes() >= worst * LogSchema.DESIGN_LOOP_HZ);
    }

    @Test
    public void typicalBusyLoopIsUnder800Bytes() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0, true);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        SplittableRandom rng = new SplittableRandom(42);
        int loops = 1000;
        long total = 0;
        long keyBytes = 0;
        int keys = 0;
        int max = 0;
        for (int i = 0; i < loops; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordPose(in.odometry.xMm / 1000, in.odometry.yMm / 1000, in.odometry.headingRad);
            m.log.recordOutputs(ctx, out);
            m.pump();
            int n = m.log.lastFrameBytes();
            total += n;
            if (i % InputLog.KEY_FRAME_EVERY == 0) {
                keyBytes += n;
                keys++;
            } else {
                max = Math.max(max, n);
            }
        }
        double mean = total / (double) loops;
        double meanKey = keyBytes / (double) keys;
        System.out.println(String.format("LogSizeTest: typical busy loop %.0f bytes mean (key frames %.0f, largest other"
                + " %d); %.2f MB for a 158 s match at 50 Hz", mean, meanKey, max, mean * 50 * 158 / 1e6));
        assertTrue("typical busy loop " + mean + " bytes, gate " + TYPICAL_GATE_BYTES, mean < TYPICAL_GATE_BYTES);
    }
}
