package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.ByteRing;
import org.firstinspires.ftc.teamcode.logging.InputLog;
import org.firstinspires.ftc.teamcode.logging.LogFixtures;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.logging.LogWriterThread;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.firstinspires.ftc.teamcode.shot.ShotArc;
import org.firstinspires.ftc.teamcode.sim.GoldenRuns;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * {@code HubViewLogTest} (docs/SIM-VIEW.md 6, the hub writer): a robot input log read back by the independent reader
 * ({@link IndependentWpilog}, from the format spec, struct values decoded from the file's own schemas) carries the
 * viewer entries with their contract types and metadata: the belief as {@code AScope/Field/Robot} in the FTC center
 * frame at the same times as {@code /Field/Robot}, the predicted arc at 10 Hz and cleared when it ends, the phase
 * ({@code auto}, then {@code ended}; {@code teleop}, {@code endgame} at 0:20 left, {@code ended}; the FLOWER-opens
 * mark at 1:00 left), and the two
 * {@code /DriverStation/*} booleans agreeing with the phase at every record; no truth, piece, or HIVE entry. A dropped
 * frame's phase and booleans are written again; the view can be turned off; {@code ascopeConvert} adds nothing to a hub
 * log; and in competition mode the file still gets every viewer entry (file-only, R704).
 */
public class HubViewLogTest {
    private static final AScopeFrame F = AScopeFrame.manual();

    /** Drives a memory log through INIT, RUNNING, and STOPPED loops of one OpMode kind; returns the bytes. */
    private static byte[] run(LogFixtures.MemoryLog m, MatchInputs.Kind kind, int init, int running, int stopped,
                              ShotArc arc, int arcFrom, int arcTo) {
        m.log.setPredictedArc(arc);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        in.match.opModeKind = kind;
        int total = init + running + stopped;
        for (int i = 0; i < total; i++) {
            LogFixtures.context(ctx, i, 0);
            in.match.phase = i < init ? MatchInputs.Phase.INIT
                    : i < init + running ? MatchInputs.Phase.RUNNING : MatchInputs.Phase.STOPPED;
            if (arc != null) {
                arc.count = i >= arcFrom && i < arcTo ? ShotArc.POINTS : 0;
            }
            m.log.recordInputs(ctx, in);
            if (i >= 3) { // no pose for the first loops: no AScope/Field/Robot record either
                m.log.recordPose(pose(i)[0], pose(i)[1], pose(i)[2]);
            }
            m.log.recordOutputs(ctx, out);
            m.pump();
        }
        m.log.stop();
        m.pump();
        return m.bytes.toByteArray();
    }

    private static double[] pose(int i) {
        return new double[] {0.5 + 0.01 * i, 1.2 - 0.005 * i, -3.0 + 0.002 * i};
    }

    private static ShotArc fullArc() {
        ShotArc a = new ShotArc();
        for (int j = 0; j < ShotArc.POINTS; j++) {
            a.xyz[3 * j] = 0.5f + 0.02f * j;
            a.xyz[3 * j + 1] = 2.0f - 0.01f * j;
            a.xyz[3 * j + 2] = 0.3f + 0.04f * j - 0.0007f * j * j;
        }
        a.count = ShotArc.POINTS;
        return a;
    }

    @Test
    public void autoRunRoundTripsThroughTheIndependentReader() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        ShotArc arc = fullArc();
        byte[] bytes = run(m, MatchInputs.Kind.AUTO, 20, 200, 5, arc, 60, 120);
        IndependentWpilog log = new IndependentWpilog(bytes);

        // types and metadata (the contract's)
        IndependentWpilog.Entry robot = log.entry(AScopeContract.ROBOT);
        assertEquals(WpiStruct.POSE2D, robot.type);
        assertEquals(AScopeContract.META_ROBOT, robot.metadata);
        IndependentWpilog.Entry predicted = log.entry(AScopeContract.PREDICTED_ARC);
        assertEquals(WpiStruct.TRANSLATION3D_ARRAY, predicted.type);
        assertEquals(AScopeContract.META_SHOT, predicted.metadata);
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        assertEquals(WpilogWriter.TYPE_STRING, phase.type);
        assertEquals(AScopeContract.META_PHASE, phase.metadata);
        assertEquals(WpilogWriter.TYPE_BOOLEAN, log.entry(AScopeContract.DS_ENABLED).type);
        assertEquals(WpilogWriter.TYPE_BOOLEAN, log.entry(AScopeContract.DS_AUTONOMOUS).type);
        for (String s : new String[] {"Translation2d", "Rotation2d", "Pose2d", "Translation3d"}) {
            assertEquals(s, WpiStruct.schema(s), log.schemas.get(s));
        }

        // the robot knows no truth, pieces, or HIVEs: those entries are absent
        assertNull(log.entry(AScopeContract.TRUTH));
        for (String n : AScopeContract.PIECE_NAMES) {
            assertNull(n, log.entry(n));
        }
        for (String n : AScopeContract.HIVE_NAMES) {
            assertNull(n, log.entry(n));
        }
        assertNull(log.entry(AScopeContract.TRUE_ARC));

        // the belief: same times as /Field/Robot, the FTC center frame, decoded from the file's schemas
        IndependentWpilog.Entry plain = log.entry("/Field/Robot");
        assertEquals(plain.times, robot.times);
        assertEquals(225 - 3, robot.times.size());
        for (int k = 0; k < robot.payloads.size(); k++) {
            double[] p = log.doubles(plain.payloads.get(k));
            Map<String, Double> s = log.decodeAll(robot.type, robot.payloads.get(k)).get(0);
            assertEquals(F.x(p[0], p[1]), s.get("translation.x"), 0.0);
            assertEquals(F.y(p[0], p[1]), s.get("translation.y"), 0.0);
            assertEquals(AScopeFrame.heading(p[2]), s.get("rotation.value"), 0.0);
        }

        // the arc: 60 points at 10 Hz while shown (60 loops of 20 ms = 1.2 s: 12 records), then one empty record
        List<Long> full = new ArrayList<>();
        int empties = 0;
        for (int k = 0; k < predicted.payloads.size(); k++) {
            byte[] p = predicted.payloads.get(k);
            if (p.length == 0) {
                empties++;
                continue;
            }
            full.add(predicted.times.get(k));
            List<Map<String, Double>> pts = log.decodeAll(predicted.type, p);
            assertEquals(ShotArc.POINTS, pts.size());
            for (int j = 0; j < ShotArc.POINTS; j += 17) {
                assertEquals(F.x(arc.x(j), arc.y(j)), pts.get(j).get("x"), 0.0);
                assertEquals(F.y(arc.x(j), arc.y(j)), pts.get(j).get("y"), 0.0);
                assertEquals(arc.z(j), pts.get(j).get("z"), 0.0);
            }
        }
        assertEquals(12, full.size());
        for (int k = 1; k < full.size(); k++) {
            assertTrue("10 Hz", full.get(k) - full.get(k - 1) >= AScopeView.ARC_PERIOD_US);
        }
        assertEquals("the first frame (none yet) and the end of the arc", 2, empties);
        assertTrue(predicted.times.get(predicted.times.size() - 1) == 120 * LogFixtures.LOOP_NS / 1000);

        // the phase: auto from the first RUNNING loop, ended at the first STOPPED loop
        assertEquals(2, phase.payloads.size());
        assertEquals(AScopeContract.AUTO, str(phase.payloads.get(0)));
        assertEquals(20 * LogFixtures.LOOP_NS / 1000, (long) phase.times.get(0));
        assertEquals(AScopeContract.ENDED, str(phase.payloads.get(1)));
        assertEquals(220 * LogFixtures.LOOP_NS / 1000, (long) phase.times.get(1));
        checkBooleans(log);
    }

    @Test
    public void teleopRunMarksTheFlowerAtOneMinuteAndReachesTheEndgameAtTwentySeconds() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        int running = (int) (125 / 0.02); // past 2:00
        byte[] bytes = run(m, MatchInputs.Kind.TELEOP, 10, running, 3, null, 0, 0);
        IndependentWpilog log = new IndependentWpilog(bytes);
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        assertEquals(3, phase.payloads.size());
        assertEquals(AScopeContract.TELEOP, str(phase.payloads.get(0)));
        assertEquals(AScopeContract.ENDGAME, str(phase.payloads.get(1)));
        assertEquals(AScopeContract.ENDED, str(phase.payloads.get(2)));
        long start = phase.times.get(0);
        assertEquals("0:20 left", 100.0, (phase.times.get(1) - start) * 1e-6, 0.021);
        IndependentWpilog.Entry marks = log.entry(LogSchema.MARKS);
        List<Long> flower = new ArrayList<>();
        for (int k = 0; k < marks.payloads.size(); k++) {
            if (str(marks.payloads.get(k)).contains(AScopeContract.FLOWER_LABEL)) {
                flower.add(marks.times.get(k));
            }
        }
        assertEquals("one FLOWER-opens mark", 1, flower.size());
        assertEquals("1:00 left", 60.0, (flower.get(0) - start) * 1e-6, 0.021);
        IndependentWpilog.Entry predicted = log.entry(AScopeContract.PREDICTED_ARC);
        assertEquals("no arc source: only the first frame's empty record", 1, predicted.payloads.size());
        checkBooleans(log);
    }

    @Test
    public void pitAndTuningRunsWriteNoPhaseAndNoBands() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        IndependentWpilog log = new IndependentWpilog(run(m, MatchInputs.Kind.PIT, 5, 50, 3, null, 0, 0));
        assertTrue(log.entry(AScopeContract.PHASE).payloads.isEmpty());
        IndependentWpilog.Entry en = log.entry(AScopeContract.DS_ENABLED);
        assertEquals("the first frame only", 1, en.payloads.size());
        assertEquals(0, en.payloads.get(0)[0]);
    }

    /** At every boolean record, the booleans equal what the phase written so far says. */
    private static void checkBooleans(IndependentWpilog log) {
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        IndependentWpilog.Entry en = log.entry(AScopeContract.DS_ENABLED);
        IndependentWpilog.Entry au = log.entry(AScopeContract.DS_AUTONOMOUS);
        assertEquals(en.times, au.times);
        assertEquals("written at the first frame", 0L, (long) en.times.get(0));
        for (int k = 0; k < en.times.size(); k++) {
            long t = en.times.get(k);
            String p = null;
            for (int j = 0; j < phase.times.size() && phase.times.get(j) <= t; j++) {
                p = str(phase.payloads.get(j));
            }
            assertEquals("Enabled at " + t, AScopeContract.enabled(p), en.payloads.get(k)[0] != 0);
            assertEquals("Autonomous at " + t, AScopeContract.autonomous(p), au.payloads.get(k)[0] != 0);
        }
        // and a boolean record wherever the phase changes what they say
        String prev = null;
        for (int j = 0; j < phase.times.size(); j++) {
            String p = str(phase.payloads.get(j));
            if (AScopeContract.enabled(p) != AScopeContract.enabled(prev)
                    || AScopeContract.autonomous(p) != AScopeContract.autonomous(prev)) {
                assertTrue("booleans at the phase change " + phase.times.get(j), en.times.contains(phase.times.get(j)));
            }
            prev = p;
        }
    }

    @Test
    public void aDroppedFrameIsWrittenAgainInTheNext() {
        // a ring that holds the header and a few frames: frames are dropped until the writer is pumped
        LogSchema schema = LogSchema.standard(LogMetadata.World.ROBOT);
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 64 * 1024);
        Inputs in = new Inputs();
        Outputs out = new Outputs();
        LoopContext ctx = new LoopContext();
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        int i = 0;
        for (; i < 5; i++) {
            loop(m, ctx, in, out, i, MatchInputs.Phase.INIT);
            m.pump();
        }
        // the phase change lands in frames that do not fit (no pump: the ring fills)
        long dropped = m.log.framesDropped();
        while (m.log.framesDropped() == dropped) {
            loop(m, ctx, in, out, i++, MatchInputs.Phase.RUNNING);
        }
        m.pump();
        loop(m, ctx, in, out, i++, MatchInputs.Phase.RUNNING);
        m.pump();
        m.log.stop();
        m.pump();
        IndependentWpilog log = new IndependentWpilog(m.bytes.toByteArray());
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        assertFalse(phase.payloads.isEmpty());
        assertEquals(AScopeContract.AUTO, str(phase.payloads.get(phase.payloads.size() - 1)));
        assertTrue(schema.hasView());
        checkBooleans(log);
        IndependentWpilog.Entry en = log.entry(AScopeContract.DS_ENABLED);
        assertEquals("enabled again after the drop", 1, en.payloads.get(en.payloads.size() - 1)[0]);
    }

    private static void loop(LogFixtures.MemoryLog m, LoopContext ctx, Inputs in, Outputs out, int i,
                             MatchInputs.Phase p) {
        LogFixtures.context(ctx, i, 0);
        in.match.phase = p;
        m.log.recordInputs(ctx, in);
        m.log.recordPose(1.0, 1.0, 0.0);
        m.log.recordOutputs(ctx, out);
    }

    @Test
    public void theViewCanBeTurnedOff() {
        LogSchema off = LogSchema.standard(LogMetadata.World.ROBOT, false);
        LogSchema on = LogSchema.standard(LogMetadata.World.ROBOT, true);
        assertFalse(off.hasView());
        assertEquals(AScopeView.worstFrameBytes(), on.worstFrameBytes() - off.worstFrameBytes());
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        ByteRing ring = new ByteRing(off.ringBytes());
        LogWriterThread w = new LogWriterThread(ring, sink(file), null, () -> 0L, LogWriterThread.DEFAULT_SYNC_PERIOD_S);
        InputLog log = new InputLog(off, LogMetadata.builder().mode("off").build(), ring, w, null);
        log.open();
        assertNull(log.view());
        log.setPredictedArc(fullArc()); // ignored
        LoopContext ctx = new LoopContext();
        Inputs in = new Inputs();
        in.match.phase = MatchInputs.Phase.RUNNING;
        for (int i = 0; i < 10; i++) {
            LogFixtures.context(ctx, i, 0);
            log.recordInputs(ctx, in);
            log.recordPose(1, 2, 3);
            log.recordOutputs(ctx, new Outputs());
            w.pump();
        }
        IndependentWpilog read = new IndependentWpilog(file.toByteArray());
        assertNotNull(read.entry("/Field/Robot"));
        for (String n : read.byName.keySet()) {
            assertFalse(n, n.startsWith(AScopeContract.ROOT) || n.startsWith("/DriverStation/")
                    || n.startsWith(WpiStruct.SCHEMA_PREFIX));
        }
    }

    @Test
    public void simInputLogsAlsoCarryTheTruth() {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.SIM, 0);
        Inputs in = new Inputs();
        LoopContext ctx = new LoopContext();
        for (int i = 0; i < 5; i++) {
            LogFixtures.context(ctx, i, 0);
            m.log.recordInputs(ctx, in);
            m.log.recordTruth(0.3, 0.4, 0.5);
            m.log.recordOutputs(ctx, new Outputs());
            m.pump();
        }
        IndependentWpilog log = new IndependentWpilog(m.bytes.toByteArray());
        IndependentWpilog.Entry t = log.entry(AScopeContract.TRUTH);
        assertEquals(AScopeContract.META_TRUTH, t.metadata);
        assertEquals(5, t.payloads.size());
        Map<String, Double> s = log.decodeAll(t.type, t.payloads.get(0)).get(0);
        assertArrayEquals(new double[] {F.x(0.3, 0.4), F.y(0.3, 0.4), AScopeFrame.heading(0.5)},
                new double[] {s.get("translation.x"), s.get("translation.y"), s.get("rotation.value")}, 0.0);
    }

    @Test
    public void ascopeConvertLeavesAHubLogAsItIs() throws Exception {
        LogFixtures.MemoryLog m = new LogFixtures.MemoryLog(LogMetadata.World.ROBOT, 0);
        byte[] bytes = run(m, MatchInputs.Kind.AUTO, 5, 30, 2, null, 0, 0);
        WpilogReader.Log in = WpilogReader.read(bytes);
        WpilogReader.Log out = WpilogReader.read(AScopeLogConvert.convert(bytes, AScopeFrame.manual()));
        assertEquals(in.entry(AScopeContract.ROBOT).records.size(), out.entry(AScopeContract.ROBOT).records.size());
        assertEquals(in.entry(AScopeContract.PHASE).records.size(), out.entry(AScopeContract.PHASE).records.size());
        int robots = 0;
        for (WpilogReader.Entry e : out.entries) {
            robots += e.name.equals(AScopeContract.ROBOT) ? 1 : 0;
        }
        assertEquals("no second robot entry", 1, robots);
    }

    /** Competition mode (R704) stops Kinetic's streaming only: the file still gets every viewer entry. */
    @Test
    public void competitionModeStillWritesTheViewerEntries() {
        LogSchema schema = LogSchema.standard(LogMetadata.World.ROBOT);
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        ByteRing ring = new ByteRing(schema.ringBytes());
        LogWriterThread w = new LogWriterThread(ring, sink(file), null, () -> 0L, LogWriterThread.DEFAULT_SYNC_PERIOD_S);
        InputLog log = new InputLog(schema, LogMetadata.builder().mode("competition").build(), ring, w, null);
        log.open();
        SimKineticPort kinetic = new SimKineticPort();
        kinetic.competitionMode(true);
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(7), SimTiming.Mode.CHARGED, kinetic,
                new RobotHooks().withRecorder(log));
        log.attachAlerts(r.robot.alerts());
        log.setPoseSource(GoldenRuns.poseOf(r.robot.state()));
        log.setPredictedArc(r.robot.shotStep().solver().arc);
        r.kind(MatchInputs.Kind.TELEOP);
        for (int i = 0; i < 20; i++) {
            r.loop();
            w.pump();
        }
        r.phase(MatchInputs.Phase.RUNNING);
        for (int i = 0; i < 50; i++) {
            r.loop();
            w.pump();
        }
        log.stop();
        w.pump();
        assertTrue(kinetic.isCompetitionMode());
        IndependentWpilog read = new IndependentWpilog(file.toByteArray());
        assertFalse(read.entry(AScopeContract.ROBOT).payloads.isEmpty());
        assertEquals(AScopeContract.TELEOP, str(read.entry(AScopeContract.PHASE).payloads.get(0)));
        checkBooleans(read);
    }

    private static LogWriterThread.Sink sink(ByteArrayOutputStream out) {
        return new LogWriterThread.Sink() {
            @Override
            public void write(byte[] b, int off, int n) {
                out.write(b, off, n);
            }

            @Override
            public void sync() {
            }

            @Override
            public void close() {
            }
        };
    }

    private static String str(byte[] p) {
        return new String(p, java.nio.charset.StandardCharsets.UTF_8);
    }
}
