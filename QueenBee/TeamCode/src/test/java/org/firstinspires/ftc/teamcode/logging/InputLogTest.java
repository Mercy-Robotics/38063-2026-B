package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.SplittableRandom;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.junit.Assume;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 {@code InputLogTest} (M1-PLAN.md 6.1): the ring is sized for 1 to 2 s of worst-case loops; on an SD
 * stall it fills, drops whole loops, and counts, never stalling the loop; every loop's records carry its loop index, so a
 * drop leaves a visible gap; records are fixed layout and read back bit for bit; no allocation per loop.
 */
public class InputLogTest {
    private static void runLoops(LogFixtures.MemoryLog m, int from, int to, Inputs in, Outputs out, SplittableRandom rng,
            boolean pump, byte[][][] keepIn) {
        LoopContext ctx = new LoopContext();
        LogRecord r = new LogRecord();
        for (int i = from; i < to; i++) {
            LogFixtures.context(ctx, i, 5_000_000_000L);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
            if (keepIn != null) {
                for (int g = 0; g < m.schema.inputGroups(); g++) {
                    r.clear();
                    m.schema.writeInput(g, in, r);
                    keepIn[i][g] = java.util.Arrays.copyOf(r.bytes(), r.length());
                }
            }
            if (pump) {
                m.pump();
            }
        }
    }

    @Test
    public void ringHoldsOneToTwoSecondsOfWorstCaseLoops() {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        double seconds = s.ringBytes() / (s.worstFrameBytes() * LogSchema.DESIGN_LOOP_HZ);
        assertTrue("ring holds " + seconds + " s of worst-case loops", seconds >= 1.0 && seconds <= 2.0);
        assertTrue("frame buffer holds the worst case", s.frameBytes() >= s.worstFrameBytes());
    }

    @Test
    public void everyLoopReadsBackBitForBitInOrder() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        int loops = 180;
        byte[][][] expected = new byte[loops][m.schema.inputGroups()][];
        runLoops(m, 0, loops, new Inputs(), new Outputs(), new SplittableRandom(7), true, expected);
        ReplayLog log = ReplayLog.parse(m.finish(), m.schema);
        assertEquals(loops, log.loops());
        assertEquals("", log.validity());
        assertEquals(loops, log.validLoops());
        for (int i = 0; i < loops; i++) {
            assertEquals(i, log.loopIndex(i));
            for (int g = 0; g < m.schema.inputGroups(); g++) {
                assertArrayEquals("loop " + i + " group " + m.schema.inputGroupName(g), expected[i][g], log.input(i, g));
            }
            LoopContext ctx = new LoopContext();
            LogRecord r = new LogRecord();
            r.load(log.loopContext(i), 0, log.loopContext(i).length);
            ctx.read(r);
            assertEquals(5_000_000_000L + i * LogFixtures.LOOP_NS, ctx.nowNs);
        }
        assertEquals(loops, m.log.framesWritten());
        assertEquals(0, m.log.framesDropped());
    }

    @Test
    public void anUnchangedGroupIsWrittenOnlyInKeyFrames() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        for (int i = 0; i < 120; i++) {
            LogFixtures.context(ctx, i, 0);
            m.log.recordInputs(ctx, in); // nothing changes after loop 0
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
        WpilogReader.Log log = WpilogReader.read(m.finish());
        int g = m.schema.inputGroupIndex("Match");
        WpilogReader.Entry e = log.entry(m.schema.inputEntryName(g));
        // Key frames at loops 0, 50, 100 (KEY_FRAME_EVERY = 50).
        assertEquals(3, e.records.size());
        assertEquals(120, log.entry(LogSchema.LOOP_INDEX).records.size());
        assertEquals("the loop context is in every frame", 120, log.entry(LogSchema.LOOP_CONTEXT).records.size());
    }

    @Test
    public void anSdStallDropsWholeLoopsCountsThemAndLeavesAGap() throws Exception {
        LogSchema s = LogSchema.standard(LogMetadata.World.ROBOT);
        // A ring that holds about 30 busy loops: the writer stops (an SD stall) for 100 loops.
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 30 * 900 + 8000);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        SplittableRandom rng = new SplittableRandom(3);
        runLoops(m, 0, 20, in, out, rng, true, null);
        long t0 = System.nanoTime();
        runLoops(m, 20, 120, in, out, rng, false, null); // stalled: nothing drains
        long stalledNs = System.nanoTime() - t0;
        assertTrue("loops were dropped", m.log.framesDropped() > 0);
        assertTrue("never stalls: 100 loops in " + stalledNs / 1e6 + " ms", stalledNs < 2_000_000_000L);
        long dropped = m.log.framesDropped();
        m.pump(); // the card answers again
        runLoops(m, 120, 200, in, out, rng, true, null);
        assertEquals("no more drops once it drains", dropped, m.log.framesDropped());
        assertFalse("LOG_DROP clears once frames fit again", m.alerts.isActive(m.alerts.find(InputLog.ALERT_LOG_DROP)));
        ReplayLog log = ReplayLog.parse(m.finish(), s);
        assertEquals(200 - dropped, log.loops());
        long lastBeforeGap = log.loopIndex(log.validLoops() - 1);
        assertEquals("replay not valid after loop " + lastBeforeGap, log.validity());
        // After the gap every loop decodes again (the first frame after a drop is a key frame).
        for (int i = log.validLoops(); i < log.loops(); i++) {
            for (int g = 0; g < s.inputGroups(); g++) {
                assertNotNull("loop " + log.loopIndex(i) + " group " + g, log.input(i, g));
            }
        }
        WpilogReader.Log raw = WpilogReader.read(m.bytes.toByteArray());
        WpilogReader.Entry droppedEntry = raw.entry(LogSchema.LOOP_DROPPED);
        assertEquals((double) dropped, droppedEntry.records.get(droppedEntry.records.size() - 1).asDouble(), 0);
    }

    @Test
    public void alertEdgesAndMarksAreKineticMarks() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        int gap = m.alerts.register("LONG_GAP", org.firstinspires.ftc.teamcode.core.Alerts.Level.WARNING);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        for (int i = 0; i < 5; i++) {
            LogFixtures.context(ctx, i, 0);
            if (i == 2) {
                m.alerts.raise(gap);
                m.log.mark("robot", "task: leave", null);
            }
            if (i == 3) {
                m.alerts.clear(gap);
            }
            m.log.recordInputs(ctx, in);
            m.log.recordOutputs(ctx, out);
        }
        m.pump();
        WpilogReader.Log log = WpilogReader.read(m.finish());
        WpilogReader.Entry marks = log.entry(LogSchema.MARKS);
        assertEquals(3, marks.records.size());
        assertEquals("{\"kind\":\"diag\",\"label\":\"LONG_GAP\",\"data\":{\"edge\":\"raise\"}}", marks.records.get(0).asString());
        assertEquals("{\"kind\":\"robot\",\"label\":\"task: leave\"}", marks.records.get(1).asString());
        assertEquals("{\"kind\":\"diag\",\"label\":\"LONG_GAP\",\"data\":{\"edge\":\"clear\"}}", marks.records.get(2).asString());
        assertEquals(40_000L, marks.records.get(0).us);
    }

    @Test
    public void aPoseIsReadableAndTheTruthEntryIsSimOnly() throws Exception {
        for (LogMetadata.World w : new LogMetadata.World[] {LogMetadata.World.ROBOT, LogMetadata.World.SIM}) {
            LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(w, 0);
            LoopContext ctx = new LoopContext();
            LogFixtures.context(ctx, 0, 0);
            m.log.recordInputs(ctx, new Inputs());
            m.log.recordPose(1.0, 2.0, 0.5);
            m.log.recordTruth(1.01, 2.0, 0.5);
            m.log.recordOutputs(ctx, new Outputs());
            WpilogReader.Log log = WpilogReader.read(m.finish());
            assertArrayEquals(new double[] {1.0, 2.0, 0.5}, log.entry(LogSchema.FIELD_ROBOT).records.get(0).asDoubles(), 0);
            if (w == LogMetadata.World.SIM) {
                assertEquals(1, log.entry(LogSchema.FIELD_TRUTH).records.size());
            } else {
                assertTrue("no truth entry in a robot log", log.entry(LogSchema.FIELD_TRUTH) == null);
            }
            assertNotNull(log.entry(LogSchema.LOOP_END));
        }
    }

    @Test
    public void poseSourcesAreReadAtStep14AndOnlyOneAlertsIsUsed() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.SIM, 0);
        double[] fused = {0.5, 0.25, 0.1};
        boolean[] valid = {false};
        m.log.setPoseSource(new PoseSource() {
            @Override public boolean poseValid() { return valid[0]; }
            @Override public double poseXM() { return fused[0]; }
            @Override public double poseYM() { return fused[1]; }
            @Override public double poseHeadingRad() { return fused[2]; }
        });
        m.log.setTruthSource(new PoseSource() {
            @Override public boolean poseValid() { return true; }
            @Override public double poseXM() { return 0.5; }
            @Override public double poseYM() { return 0.26; }
            @Override public double poseHeadingRad() { return 0.1; }
        });
        org.firstinspires.ftc.teamcode.core.Alerts other = new org.firstinspires.ftc.teamcode.core.Alerts();
        m.log.attachAlerts(other);
        assertTrue("the first Alerts wins", other.find(InputLog.ALERT_LOG_OFF) < 0);
        assertTrue(m.alerts.find(InputLog.ALERT_LOG_OFF) >= 0);
        LoopContext ctx = new LoopContext();
        for (int i = 0; i < 3; i++) {
            valid[0] = i > 0;
            LogFixtures.context(ctx, i, 0);
            m.log.recordInputs(ctx, new Inputs());
            m.log.recordOutputs(ctx, new Outputs());
        }
        WpilogReader.Log log = WpilogReader.read(m.finish());
        assertEquals("no pose until the source is valid", 2, log.entry(LogSchema.FIELD_ROBOT).records.size());
        assertEquals(3, log.entry(LogSchema.FIELD_TRUTH).records.size());
        assertArrayEquals(new double[] {0.5, 0.26, 0.1}, log.entry(LogSchema.FIELD_TRUTH).records.get(0).asDoubles(), 0);
    }

    @Test
    public void aLoopThatNeverReachedStep14KeepsItsInputs() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        LoopContext ctx = new LoopContext();
        LogFixtures.context(ctx, 0, 0);
        m.log.recordInputs(ctx, new Inputs());
        LogFixtures.context(ctx, 1, 0);
        m.log.recordInputs(ctx, new Inputs());
        m.log.recordOutputs(ctx, new Outputs());
        ReplayLog log = ReplayLog.parse(m.finish(), m.schema);
        assertEquals(2, log.loops());
        assertFalse(m.log.isOff());
    }

    @Test
    public void recordingAllocatesNothingPerLoop() {
        AllocMeter meter = AllocMeter.create();
        Assume.assumeTrue("the JVM reports allocated bytes", meter != null);
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.SIM, 0, true);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        SplittableRandom rng = new SplittableRandom(11);
        int gap = m.alerts.register("LONG_GAP", org.firstinspires.ftc.teamcode.core.Alerts.Level.WARNING);
        for (int i = 0; i < 2000; i++) {
            LogFixtures.context(ctx, i, 0);
            LogFixtures.busy(in, out, i, rng);
            m.log.recordInputs(ctx, in);
            m.log.recordTruth(0.1 * i, 0, 0);
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
        long[] next = {2000};
        Runnable tenThousand = () -> {
            for (int k = 0; k < 10_000; k++) {
                long i = next[0]++;
                LogFixtures.context(ctx, i, 0);
                in.odometry.xMm = i;
                in.limelight.txDeg[0] = 0.001 * i;
                out.turret.power = (i % 100) / 100.0;
                m.alerts.set(gap, i % 500 == 0);
                m.log.recordInputs(ctx, in);
                m.log.recordPose(0.1 * i, 0, 0);
                m.log.recordTruth(0.1 * i, 0, 0);
                m.log.mark("robot", "task", null);
                m.log.recordOutputs(ctx, out);
                m.pump();
            }
        };
        long[] windows = new long[5];
        java.util.Arrays.fill(windows, -1);
        long steady = meter.steadyState(tenThousand, windows.length, windows);
        System.out.println("InputLogTest: bytes per 10,000 logged loops after 2,000 warm-up, by window: "
                + java.util.Arrays.toString(windows));
        assertEquals("steady-state bytes allocated by 10,000 logged loops (InputLog and the inline writer)", 0, steady);
        assertTrue(m.discarded > 0);
    }
}
