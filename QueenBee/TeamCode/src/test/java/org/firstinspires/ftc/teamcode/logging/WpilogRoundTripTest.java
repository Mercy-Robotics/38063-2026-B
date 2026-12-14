package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Map;

import org.junit.Test;

/**
 * TEST-PLAN.md 4.18 {@code WpilogRoundTripTest} (M1-PLAN.md 6.1): a written WPILOG reads back with every entry, type, and
 * metadata JSON; and the writer's bytes equal a fixture that Kinetic's own writer made ({@code logging/kinetic-fixture
 * .wpilog}, from {@code make-kinetic-fixture.mjs} over the app's {@code wpilog.ts} and {@code wpilogMap.ts}): entry names
 * with a leading '/', the types, pose metadata, and {@code Kinetic/Marks} with the kinds robot, shot, and diag. The app's
 * own import of those bytes is {@code kinetic-fixture.import.json}. Re-made at M8 and every Kinetic re-pin.
 */
public class WpilogRoundTripTest {
    private static final String EXTRA = "{\"source\":\"queenbee\",\"format\":1,\"fixture\":\"kinetic-import\"}";

    /** The same calls as make-kinetic-fixture.mjs, through Queen Bee's writer. */
    static byte[] queenBeeFixture() {
        WpilogWriter w = WpilogWriter.growable();
        w.header(EXTRA);
        w.start(1, "/Field/Robot", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose("pose", "pedro"), 0);
        w.start(2, "/Field/Truth", WpilogWriter.TYPE_DOUBLE_ARRAY, LogMetadataJson.pose(null, "pedro"), 0);
        w.start(3, "/Loop/Index", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(4, "/Loop/DtS", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value(null, "Loop", "s"), 0);
        w.start(5, "/Loop/LongGap", WpilogWriter.TYPE_BOOLEAN, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(6, "/Loop/Alerts", WpilogWriter.TYPE_STRING_ARRAY, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(7, "/Loop/Mode", WpilogWriter.TYPE_STRING, LogMetadataJson.value(null, "Loop", null), 0);
        w.start(8, LogSchema.MARKS, WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS, 0);
        for (int i = 0; i < 2; i++) {
            long us = 20000L * i;
            w.appendDouble(3, us, i);
            w.appendDouble(4, us, i == 0 ? 0 : 0.02);
            w.appendBoolean(5, us, false);
            w.appendPose(1, us, 0.5 + 0.25 * i, -1.25, 1.5707963267948966);
            w.appendPose(2, us, 0.5 + 0.25 * i, -1.25, 1.5);
        }
        w.appendStrings(6, 20000, new String[] {"LONG_GAP", "DRIVE_NAN"}, 2);
        w.appendString(7, 20000, "AUTO");
        w.appendMark(8, 20000, "robot", "task: leave", null);
        w.appendMark(8, 20000, "shot", "release", "{\"n\":1}");
        w.appendMark(8, 20000, "diag", "LONG_GAP", null);
        return w.toBytes();
    }

    @Test
    public void writerBytesEqualKineticFixture() throws Exception {
        byte[] fixture = LogTestFiles.readBytes(LogTestFiles.resource("logging/kinetic-fixture.wpilog"));
        byte[] ours = queenBeeFixture();
        assertEquals("fixture length", fixture.length, ours.length);
        for (int i = 0; i < fixture.length; i++) {
            if (fixture[i] != ours[i]) {
                throw new AssertionError("first byte difference at offset " + i + ": Kinetic " + (fixture[i] & 0xFF)
                        + ", Queen Bee " + (ours[i] & 0xFF));
            }
        }
    }

    @Test
    public void readerReadsTheKineticFixtureAsKineticImportsIt() throws Exception {
        WpilogReader.Log log = WpilogReader.read(LogTestFiles.readBytes(LogTestFiles.resource("logging/kinetic-fixture.wpilog")));
        String expected = LogTestFiles.readText(LogTestFiles.resource("logging/kinetic-fixture.import.json"));
        assertEquals(EXTRA, log.extraHeader);
        assertEquals(0, log.badRecords);
        assertFalse(log.truncated);
        // Every topic the app imported is here with the same name (one leading '/' stripped), type, and sample count.
        String[] names = {"Field/Robot", "Field/Truth", "Loop/Index", "Loop/DtS", "Loop/LongGap", "Loop/Alerts", "Loop/Mode"};
        int[] samples = {2, 2, 2, 2, 2, 1, 1};
        for (int i = 0; i < names.length; i++) {
            WpilogReader.Entry e = log.entry("/" + names[i]);
            assertTrue(names[i] + " present", e != null);
            assertTrue(names[i] + " in the app's import", expected.contains("\"name\": \"" + names[i] + "\""));
            assertEquals(names[i] + " samples", samples[i], e.records.size());
            assertTrue(names[i] + " type in the import", expected.contains("\"type\": \"" + e.type + "\""));
        }
        // Pose metadata: the kind, units, and frame the app reads as a pose in the Pedro frame (role kept when set).
        Map<String, String> robot = LogMetadata.parseFlat(log.entry("/Field/Robot").metadata);
        assertEquals("kinetic", robot.get("source"));
        assertEquals("pose", robot.get("kind"));
        assertEquals("m", robot.get("units"));
        assertEquals("pedro", robot.get("frame"));
        assertEquals("pose", robot.get("role"));
        Map<String, String> truth = LogMetadata.parseFlat(log.entry("/Field/Truth").metadata);
        assertEquals("pose", truth.get("kind"));
        assertEquals("pedro", truth.get("frame"));
        assertFalse("Field/Truth has no role", truth.containsKey("role"));
        assertArrayEquals(new double[] {0.75, -1.25, 1.5}, log.entry("/Field/Truth").records.get(1).asDoubles(), 0);
        // Marks: one string entry without a leading '/', JSON records of the kinds robot, shot, diag.
        WpilogReader.Entry marks = log.entry("Kinetic/Marks");
        assertEquals(3, marks.records.size());
        assertEquals("{\"kind\":\"robot\",\"label\":\"task: leave\"}", marks.records.get(0).asString());
        assertEquals("{\"kind\":\"shot\",\"label\":\"release\",\"data\":{\"n\":1}}", marks.records.get(1).asString());
        assertEquals("{\"kind\":\"diag\",\"label\":\"LONG_GAP\"}", marks.records.get(2).asString());
        assertTrue(expected.contains("\"kind\": \"robot\"") && expected.contains("\"kind\": \"shot\"")
                && expected.contains("\"kind\": \"diag\""));
        assertTrue("the app skipped nothing", expected.contains("\"skipped\": []"));
        assertArrayEquals(new String[] {"LONG_GAP", "DRIVE_NAN"}, log.entry("/Loop/Alerts").records.get(0).asStrings());
        assertEquals("AUTO", log.entry("/Loop/Mode").records.get(0).asString());
    }

    @Test
    public void everyTypeRoundTrips() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("{\"x\":\"é中😀\"}");
        w.start(1, "/A/Double", WpilogWriter.TYPE_DOUBLE, LogMetadataJson.value("measured", "A", "m"), 0);
        w.start(2, "/A/Bool", WpilogWriter.TYPE_BOOLEAN, "", 0);
        w.start(3, "/A/Text", WpilogWriter.TYPE_STRING, "", 0);
        w.start(4, "/A/Array", WpilogWriter.TYPE_DOUBLE_ARRAY, "", 0);
        w.start(5, "/A/Texts", WpilogWriter.TYPE_STRING_ARRAY, "", 0);
        w.start(300, "/Inputs/Turret", WpilogWriter.TYPE_RAW, LogMetadataJson.raw("Turret"), 0);
        double[] specials = {-0.0, Double.NaN, Double.longBitsToDouble(0x7ff8000000000123L), Double.MIN_VALUE,
            Double.POSITIVE_INFINITY, 1e300};
        long us = 70_000_000_000L; // needs a 5-byte timestamp
        for (double d : specials) {
            w.appendDouble(1, us, d);
        }
        w.appendBoolean(2, us, true);
        w.appendString(3, us, "quote \" back \\ é");
        w.appendDoubles(4, us, specials, specials.length);
        w.appendStrings(5, us, new String[] {"", "a", "中"}, 3);
        byte[] raw = new byte[300];
        for (int i = 0; i < raw.length; i++) {
            raw[i] = (byte) i;
        }
        w.appendRaw(300, us, raw, 0, raw.length);
        w.setMetadata(2, "{\"source\":\"kinetic\",\"role\":\"atTarget\"}", us);
        w.finish(3, us + 1);

        WpilogReader.Log log = WpilogReader.read(w.toBytes());
        assertEquals("{\"x\":\"é中😀\"}", log.extraHeader);
        assertEquals(0, log.badRecords);
        assertEquals("{\"source\":\"kinetic\",\"role\":\"measured\",\"group\":\"A\",\"units\":\"m\"}",
                log.entry("/A/Double").metadata);
        WpilogReader.Entry d = log.entry("/A/Double");
        for (int i = 0; i < specials.length; i++) {
            assertEquals(Double.doubleToRawLongBits(specials[i]),
                    Double.doubleToRawLongBits(d.records.get(i).asDouble()));
            assertEquals(us, d.records.get(i).us);
        }
        assertTrue(log.entry("/A/Bool").records.get(0).asBoolean());
        assertEquals("{\"source\":\"kinetic\",\"role\":\"atTarget\"}", log.entry("/A/Bool").metadata);
        assertEquals("quote \" back \\ é", log.entry("/A/Text").records.get(0).asString());
        assertEquals(us + 1, log.entry("/A/Text").finishUs);
        double[] back = log.entry("/A/Array").records.get(0).asDoubles();
        for (int i = 0; i < specials.length; i++) {
            assertEquals(Double.doubleToRawLongBits(specials[i]), Double.doubleToRawLongBits(back[i]));
        }
        assertArrayEquals(new String[] {"", "a", "中"}, log.entry("/A/Texts").records.get(0).asStrings());
        WpilogReader.Entry r = log.entry("/Inputs/Turret");
        assertEquals(WpilogWriter.TYPE_RAW, r.type);
        assertEquals(300, r.id);
        assertArrayEquals(raw, r.records.get(0).payload);
        assertEquals("queenbee", LogMetadata.parseFlat(r.metadata).get("source"));
    }

    @Test
    public void aMarkLabelIsEscapedAsJson() throws Exception {
        WpilogWriter w = WpilogWriter.growable();
        w.header("");
        w.start(1, LogSchema.MARKS, WpilogWriter.TYPE_STRING, LogMetadataJson.MARKS, 0);
        w.appendMark(1, 5, "diag", "a \"b\" \\ c\n\u0001 é", null);
        WpilogReader.Log log = WpilogReader.read(w.toBytes());
        assertEquals("{\"kind\":\"diag\",\"label\":\"a \\\"b\\\" \\\\ c\\n\\u0001 é\"}",
                log.entry(LogSchema.MARKS).records.get(0).asString());
    }

    @Test
    public void aCutOffFileReadsUpToTheLastWholeRecord() throws Exception {
        byte[] whole = queenBeeFixture();
        WpilogReader.Log full = WpilogReader.read(whole);
        int records = full.records.size();
        WpilogReader.Log cut = WpilogReader.read(whole, whole.length - 3);
        assertTrue(cut.truncated);
        assertEquals(records - 1, cut.records.size());
        assertEquals(0, cut.badRecords);
    }

    @Test
    public void aFixedBufferOverflowsWithoutThrowing() {
        WpilogWriter w = new WpilogWriter(32, false);
        w.header("");
        w.appendDouble(1, 0, 1.0);
        assertFalse(w.overflowed());
        w.appendDoubles(1, 0, new double[8], 8);
        assertTrue(w.overflowed());
        int size = w.size();
        w.appendBoolean(1, 0, true);
        assertEquals("nothing is written after an overflow", size, w.size());
        w.clear();
        assertFalse(w.overflowed());
        assertEquals(0, w.size());
    }

    @Test(expected = WpilogReader.FormatException.class)
    public void aFileWithoutTheHeaderIsRefused() throws Exception {
        WpilogReader.read(new byte[] {'N', 'O', 'T', 'L', 'O', 'G', 0, 1, 0, 0, 0, 0});
    }
}
