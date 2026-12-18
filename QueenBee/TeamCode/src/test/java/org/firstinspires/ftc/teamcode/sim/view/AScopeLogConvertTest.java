package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.LogMetadataJson;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.logging.WpilogReader;
import org.firstinspires.ftc.teamcode.logging.WpilogWriter;
import org.junit.Test;

import java.nio.charset.StandardCharsets;
import java.util.Map;

/**
 * {@code AScopeLogConvertTest} (SIM-3D-DESIGN 7, fallback replay; the viewer contract G47): a log with only Kinetic's
 * {@code /Field/Robot} and {@code /Field/Truth} poses gains {@code AScope/Field/Robot} and {@code AScope/Field/Truth}
 * Pose2d records at the same times, in the FTC center frame, with the contract's metadata and the schemas, and its
 * {@code practice} phase marks give {@code AScope/Match/Phase}; every original entry and record is kept; converting
 * again adds nothing. Finished entries stay finished, each missing schema is added by name, a reused entry id is
 * refused, and unreadable records are counted.
 */
public class AScopeLogConvertTest {
    @Test
    public void addsTheStructPosesAndKeepsEverything() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("{\"x\":1}");
        w.start(1, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        w.start(2, "/Field/Truth", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        w.start(3, "/Loop/Index", WpilogWriter.TYPE_DOUBLE, "", 0);
        w.start(4, "Kinetic/Marks", WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS, 0);
        w.appendMark(4, 0L, "practice", "TRANSITION", "{\"phase\":\"transition\"}");
        w.appendMark(4, 10_000L, "shot", "Launch 1", null);
        w.appendMark(4, 20_000L, "practice", "TELEOP", "{\"phase\":\"teleop\"}");
        w.appendMark(4, 30_000L, "practice", "odd", "{\"phase\":\"warmup\"}");
        for (int i = 0; i < 3; i++) {
            long us = 20_000L * i;
            w.appendPose(1, us, 0.5 + 0.1 * i, 1.0, 0.25 * i);
            w.appendPose(2, us, 0.5 + 0.1 * i, 1.5, 0.0);
            w.appendDouble(3, us, i);
        }
        byte[] out = AScopeLogConvert.convert(w.toBytes(), AScopeFrame.manual());
        IndependentWpilog log = new IndependentWpilog(out);
        assertEquals("{\"x\":1}", log.extraHeader);
        assertEquals(3, log.entry("/Loop/Index").payloads.size());
        assertEquals(3, log.entry("/Field/Robot").payloads.size());
        IndependentWpilog.Entry robot = log.entry(AScopeContract.ROBOT);
        IndependentWpilog.Entry truth = log.entry(AScopeContract.TRUTH);
        assertNotNull(robot);
        assertNotNull(truth);
        assertEquals(WpiStruct.POSE2D, robot.type);
        assertEquals("{\"role\":\"estimatedPose\",\"frame\":\"ftc\"}", robot.metadata);
        assertEquals("{\"role\":\"truthPose\",\"frame\":\"ftc\"}", truth.metadata);
        IndependentWpilog.Entry phase = log.entry(AScopeContract.PHASE);
        assertEquals("{\"role\":\"matchPhase\"}", phase.metadata);
        assertEquals(2, phase.payloads.size());
        assertEquals("transition", new String(phase.payloads.get(0), StandardCharsets.UTF_8));
        assertEquals("teleop", new String(phase.payloads.get(1), StandardCharsets.UTF_8));
        assertEquals(Long.valueOf(20_000L), phase.times.get(1));
        assertEquals(4, log.entry("Kinetic/Marks").payloads.size());
        assertEquals(log.entry("/Field/Robot").times, robot.times);
        AScopeFrame f = AScopeFrame.manual();
        for (int i = 0; i < 3; i++) {
            double[] p = log.doubles(log.entry("/Field/Robot").payloads.get(i));
            Map<String, Double> a = log.decodeAll(robot.type, robot.payloads.get(i)).get(0);
            assertArrayEquals(new double[]{f.x(p[0], p[1]), f.y(p[0], p[1]), AScopeFrame.heading(p[2])},
                    new double[]{a.get("translation.x"), a.get("translation.y"), a.get("rotation.value")}, 1e-12);
        }
        // a second pass finds the struct poses already there and adds no second copy
        IndependentWpilog twice = new IndependentWpilog(AScopeLogConvert.convert(out, AScopeFrame.manual()));
        assertEquals(log.byName.keySet(), twice.byName.keySet());
        assertEquals(3, twice.entry(AScopeContract.ROBOT).payloads.size());
        assertEquals(2, twice.entry(AScopeContract.PHASE).payloads.size());
    }

    @Test
    public void aRobotLogHasNoTruth() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        w.start(7, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        w.appendPose(7, 5L, 1.0, 1.0, 0.0);
        IndependentWpilog log = new IndependentWpilog(AScopeLogConvert.convert(w.toBytes(), AScopeFrame.manual()));
        assertNotNull(log.entry(AScopeContract.ROBOT));
        assertNull(log.entry(AScopeContract.TRUTH));
        assertNull("no marks, no phase", log.entry(AScopeContract.PHASE));
        assertNotNull(log.schemas.get("Pose2d"));
    }

    @Test
    public void marksWithNoContractPhaseGiveNoPhaseEntry() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        w.start(1, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, "", 0);
        w.start(2, "Kinetic/Marks", WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS, 0);
        w.appendMark(2, 0L, "diag", "start", null);
        w.appendMark(2, 5L, "practice", "odd", "{\"phase\":\"warmup\"}");
        w.appendPose(1, 5L, 1.0, 1.0, 0.0);
        IndependentWpilog log = new IndependentWpilog(AScopeLogConvert.convert(w.toBytes(), AScopeFrame.manual()));
        assertNull("no phase mark, no always-empty phase track", log.entry(AScopeContract.PHASE));
        assertEquals(2, log.entry("Kinetic/Marks").payloads.size());
    }

    @Test
    public void keepsFinishesAndAddsOnlyTheMissingSchemas() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        w.start(1, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, "", 0);
        w.start(2, "/Loop/Index", WpilogWriter.TYPE_DOUBLE, "", 0);
        w.start(3, WpiStruct.SCHEMA_PREFIX + "Pose2d", WpiStruct.TYPE_SCHEMA, "", 0);
        w.appendString(3, 0, WpiStruct.schema("Pose2d"));
        w.appendPose(1, 10L, 1.0, 1.0, 0.0);
        w.appendDouble(2, 10L, 1.0);
        w.finish(2, 20L);
        WpilogReader.Log out = WpilogReader.read(AScopeLogConvert.convert(w.toBytes(), AScopeFrame.manual()));
        assertEquals(0, out.badRecords);
        assertEquals(20L, out.entry("/Loop/Index").finishUs);
        assertEquals(-1L, out.entry("/Field/Robot").finishUs);
        for (String name : WpiStruct.NAMES) {
            int n = 0;
            for (WpilogReader.Entry e : out.entries) {
                if (e.name.equals(WpiStruct.SCHEMA_PREFIX + name)) {
                    n++;
                    assertEquals(WpiStruct.schema(name), e.records.get(0).asString());
                }
            }
            assertEquals(name, 1, n);
        }
        assertEquals(1, out.entry(AScopeContract.ROBOT).records.size());
    }

    @Test
    public void refusesAReusedIdAndCountsUnreadableRecords() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        w.start(1, "/A", WpilogWriter.TYPE_DOUBLE, "", 0);
        w.appendDouble(1, 1L, 1.0);
        w.finish(1, 2L);
        w.start(1, "/B", WpilogWriter.TYPE_DOUBLE, "", 3L);
        try {
            AScopeLogConvert.convert(w.toBytes(), AScopeFrame.manual());
            fail("a reused entry id must be refused");
        } catch (WpilogReader.FormatException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("entry id 1"));
        }
        WpilogWriter bad = WpilogWriter.growable();
        bad.header("");
        bad.start(1, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, "", 0);
        bad.appendRaw(1, 1L, new byte[5], 0, 5);
        bad.appendPose(1, 2L, 1.0, 1.0, 0.0);
        AScopeLogConvert.Result r = AScopeLogConvert.run(bad.toBytes(), AScopeFrame.manual());
        assertEquals(1, r.badRecords);
        assertEquals(1, WpilogReader.read(r.bytes).entry(AScopeContract.ROBOT).records.size());
    }

    @Test
    public void onlyPracticeMarksWithAContractPhaseCount() {
        assertEquals("ended", AScopeLogConvert.practicePhase(
                "{\"kind\":\"practice\",\"label\":\"END\",\"data\":{\"phase\":\"ended\"}}"));
        assertEquals("auto", AScopeLogConvert.practicePhase("{\"kind\": \"practice\", \"data\": {\"phase\": \"auto\"}}"));
        assertNull(AScopeLogConvert.practicePhase("{\"kind\":\"shot\",\"label\":\"Launch 1\"}"));
        assertNull(AScopeLogConvert.practicePhase("{\"kind\":\"practice\",\"label\":\"x\"}"));
        assertNull(AScopeLogConvert.practicePhase("{\"kind\":\"practice\",\"data\":{\"phase\":\"INIT\"}}"));
        assertNull(AScopeLogConvert.practicePhase(null));
    }
}
