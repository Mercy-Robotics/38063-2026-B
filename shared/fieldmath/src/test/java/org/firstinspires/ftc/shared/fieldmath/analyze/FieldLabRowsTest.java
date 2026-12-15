package org.firstinspires.ftc.shared.fieldmath.analyze;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.PrintStream;
import java.io.Writer;
import java.nio.charset.Charset;
import java.util.LinkedHashMap;
import java.util.Map;
import org.firstinspires.ftc.shared.bench.PathfinderKernel;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Cpu;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Limelight;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Pinpoint;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * The FIELDLAB-to-ANALYZE contract (M2 integration): card files written the way the FieldLab cards write them (through
 * {@link CardFormat#writer}, the {@link CardFormat} row vocabulary, and FIELDLAB's conventions: {@code i} = -1 rows for
 * a missing device, failed calls with a note, context rows, {@code FIRST2S}, a first loop with period 0, {@code c1} to
 * {@code c4} parts, {@code id} -1 for a frame with no tag, K7grid's run of many builds, bytes -1 without a meter, FL-16's
 * counts and context keys) give the right section, with no row silently lost and no row wrongly counted. The numbers
 * are synthetic and round.
 */
public class FieldLabRowsTest {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final String EMPTY = "{\"schema\": 1, \"note\": \"synthetic\", \"values\": {}}\n";
    private static final long MS = 1_000_000L;

    private File tmp;
    private File cards;
    private File data;
    private String out;

    @Before
    public void setUp() throws IOException {
        tmp = File.createTempFile("fieldlab-rows", "");
        assertTrue(tmp.delete());
        assertTrue(tmp.mkdirs());
        cards = new File(tmp, "cards");
        assertTrue(cards.mkdirs());
        data = new File(tmp, "fieldlab.json");
        write(data, EMPTY);
    }

    @After
    public void tearDown() {
        delete(tmp);
    }

    // ------------------------------------------------------------------------------------------------------ helpers

    /** The header CardFile writes, plus extras. */
    private static Map<String, String> header(String card, int run, String mode, String... extra) {
        Map<String, String> h = new LinkedHashMap<String, String>();
        h.put(CardFormat.H_CARD, card);
        h.put(CardFormat.H_METHOD, card + "/1");
        h.put(CardFormat.H_FIELDLAB, "0000000");
        h.put(CardFormat.H_SDK, "12");
        h.put(CardFormat.H_HUB, "test");
        h.put(CardFormat.H_RUN, Integer.toString(run));
        h.put(CardFormat.H_START, "2027-01-03T10:00:00");
        h.put(CardFormat.H_MODE, mode);
        for (int i = 0; i + 1 < extra.length; i += 2) {
            h.put(extra[i], extra[i + 1]);
        }
        return h;
    }

    private void save(CsvTable.Writer w, Map<String, String> header) throws IOException {
        String card = header.get(CardFormat.H_CARD);
        int run = Integer.parseInt(header.get(CardFormat.H_RUN));
        write(new File(cards, CardFormat.fileName(card, "20270103", run)), w.toText(header));
    }

    private FieldLabData.Section analyze(String card) throws IOException {
        String[] args = {"--card", card, "--runs", cards.getPath(), "--date", "2027-01-03", "--by", "ZZ", "--field",
                "test", "--data", data.getPath()};
        ByteArrayOutputStream buf = new ByteArrayOutputStream();
        int code = FieldLabAnalyze.run(args, new PrintStream(buf, true));
        out = new String(buf.toByteArray(), UTF8);
        assertEquals(out, 0, code);
        FieldLabData.Section s = FieldLabData.load(data).section(FieldLabAnalyze.analyzer(card).section());
        assertNotNull(out, s);
        return s;
    }

    private void assertNoUnknownRows() {
        assertFalse(out, out.contains("unknown"));
        assertFalse(out, out.contains("ignored"));
    }

    // ------------------------------------------------------------------------------------------------------- FL-01

    private static void fl01(CsvTable.Writer w, String section, String kind, long i, long ns, String note) {
        w.row();
        w.set(0, section).set(1, kind).set(2, i).set(3, ns).set(4, note);
    }

    @Test
    public void fl01RowsAsFieldLabWritesThem() throws IOException {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL01, 64);
        for (int i = 0; i < 4; i++) {
            fl01(w, CardFormat.FL01_COST, Tx.BULK_CH, i, 2 * MS, "");
        }
        fl01(w, CardFormat.FL01_COST, Tx.BULK_CH, 4, 0L, "exception IOException"); // a failed call
        fl01(w, CardFormat.FL01_COST, Tx.WRITE_SERVO, CardFormat.FL01_NOT_A_SAMPLE, 0L, CardFormat.FL01_NOTE_ABSENT);
        fl01(w, CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_CH_BASELINE, 0, 2 * MS, "");
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_BULK, 0, 2 * MS, CardFormat.FL01_EH_OK);
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_BULK, 1, 250 * MS, CardFormat.FL01_EH_FAIL);
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_BULK, 2, 250 * MS, CardFormat.FL01_EH_FAIL);
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_SET_POWER, 0, 250 * MS, "");
        fl01(w, CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_CH_SIDE_PROBE, 0, 2 * MS, "");
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_SIDE_THREAD_STALLS_CH, 0, 2 * MS, "false");
        fl01(w, CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_SIDE_PROBE_CALLS, 0, 900, "");
        fl01(w, CardFormat.FL01_EH_TIMEOUT, Tx.EH_RECONNECT, 0, 1500 * MS, "EH back");
        fl01(w, CardFormat.FL01_I2C_FAIL, Tx.FAIL_PINPOINT, 0, 50 * MS, Tx.REPORTED_EXCEPTION + " IOException");
        fl01(w, CardFormat.FL01_I2C_FAIL, Tx.FAIL_PINPOINT, 1, 50 * MS, Tx.REPORTED_EXCEPTION + " IOException");
        fl01(w, CardFormat.FL01_I2C_FAIL, Tx.FAIL_COLOR_V3, 0, 1 * MS, Tx.REPORTED_CHANGED);
        fl01(w, CardFormat.FL01_FLAG, CardFormat.FL01_BULK_CH_REF, 0, 2 * MS, "");
        fl01(w, CardFormat.FL01_FLAG, CardFormat.FL01_OVER_CURRENT_AFTER_BULK, 0, MS / 100, "");
        fl01(w, CardFormat.FL01_FLAG, Tx.OVER_CURRENT_BIT_IN_BULK, 0, MS / 100, "true");
        fl01(w, CardFormat.FL01_FLAG, Tx.REV2M_NOTE, 0L, 0L, CardFormat.FL01_NOTE_ABSENT + ": no REV 2m");
        save(w, header(CardFormat.FL01, 1, CardFormat.FL01_COST));
        // A second file whose only flag row is a missing device: it must not record overCurrentBitInBulk false.
        CsvTable.Writer w2 = CardFormat.writer(CardFormat.FL01, 4);
        fl01(w2, CardFormat.FL01_FLAG, Tx.OVER_CURRENT_BIT_IN_BULK, CardFormat.FL01_NOT_A_SAMPLE, 0L,
                CardFormat.FL01_NOTE_ABSENT + ": needs the CH and frontLeft");
        save(w2, header(CardFormat.FL01, 2, CardFormat.FL01_FLAG));

        FieldLabData.Section s = analyze(CardFormat.FL01);
        assertNoUnknownRows();
        Distribution bulk = s.dist(Tx.BULK_CH);
        assertEquals("the failed call is not a 0 ms sample", 4, bulk.n);
        assertEquals(2.0, bulk.p50, 1e-9);
        assertNull("an absent device is not measured", s.dist(Tx.WRITE_SERVO));
        assertTrue(out, out.contains("1 failed calls"));
        FieldLabData.Section eh = s.child(Tx.EH_TIMEOUT);
        assertEquals("only the failing reads time the timeout", 2, eh.dist(Tx.EH_BULK).n);
        assertEquals(Boolean.FALSE, eh.bool(Tx.EH_SIDE_THREAD_STALLS_CH));
        assertEquals(1, eh.dist(Tx.EH_RECONNECT).n);
        FieldLabData.Section fail = s.child(Tx.I2C_FAIL);
        assertEquals(Tx.REPORTED_EXCEPTION, fail.child(Tx.FAIL_PINPOINT).text(Tx.FAIL_REPORTED));
        assertEquals(Tx.REPORTED_CHANGED, fail.child(Tx.FAIL_COLOR_V3).text(Tx.FAIL_REPORTED));
        assertEquals(Boolean.TRUE, s.bool(Tx.OVER_CURRENT_BIT_IN_BULK));
        assertTrue(s.text(Tx.REV2M_NOTE).startsWith(CardFormat.FL01_NOTE_ABSENT));
        assertTrue(out, out.contains("context " + CardFormat.FL01_CH_BASELINE));
    }

    @Test
    public void fl01KeepsRev2mNoteOutWhenTheRegisterPathWasTimed() throws IOException {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL01, 8);
        fl01(w, CardFormat.FL01_FLAG, Tx.REV2M_NOTE, 0L, 0L, "register path ok");
        fl01(w, CardFormat.FL01_COST, Tx.I2C_REV2M_STATUS, 0, MS, "");
        fl01(w, CardFormat.FL01_COST, Tx.I2C_REV2M_RANGE, 0, MS, "");
        save(w, header(CardFormat.FL01, 1, "rev2m"));
        FieldLabData.Section s = analyze(CardFormat.FL01);
        assertNull(s.text(Tx.REV2M_NOTE));
        assertEquals(1, s.dist(Tx.I2C_REV2M_STATUS).n);
    }

    // ------------------------------------------------------------------------------------------------------- FL-02

    private static void fl02(CsvTable.Writer w, String mix, String variant, long loop, long periodNs) {
        w.row();
        w.set(0, mix).set(1, variant).set(2, loop).set(3, loop * periodNs).set(4, loop == 0 ? 0L : periodNs)
                .set(5, 0L).set(6, 0L).set(7, 0L).set(8, 0L);
    }

    @Test
    public void fl02RowsAsFieldLabWritesThem() throws IOException {
        CsvTable.Writer quiet = CardFormat.writer(CardFormat.FL02, 16);
        for (int i = 0; i < 5; i++) {
            fl02(quiet, "QUIET", Loop.LAPTOP, i, 10 * MS);
        }
        save(quiet, header(CardFormat.FL02, 1, "QUIET/" + Loop.LAPTOP, Loop.MAIN_CGROUP, "/top-app",
                Loop.WORKER_CGROUP, "/background", Loop.MAIN_PRIORITY, "nice -10 java 5", Loop.WORKER_PRIORITY,
                "nice 0 java 4"));
        CsvTable.Writer first = CardFormat.writer(CardFormat.FL02, 16);
        for (int i = 0; i < 3; i++) {
            fl02(first, CardFormat.FL02_MIX_FIRST_TWO_S, Loop.WARM, i, 20 * MS);
        }
        save(first, header(CardFormat.FL02, 2, Loop.FIRST_TWO_S + "/" + Loop.WARM, Loop.MAIN_CGROUP, "/top-app",
                Loop.WORKER_CGROUP, "none", Loop.MAIN_PRIORITY, "nice -10 java 5", Loop.WORKER_PRIORITY, "none"));

        FieldLabData.Section s = analyze(CardFormat.FL02);
        assertNoUnknownRows();
        Distribution q = s.child(Loop.QUIET).dist(Loop.LAPTOP);
        assertEquals("the first loop starts the clock and is not a period", 4, q.n);
        assertEquals(10.0, q.p50, 1e-9);
        assertEquals(2, s.child(Loop.FIRST_TWO_S).dist(Loop.WARM).n);
        FieldLabData.Section th = s.child(Loop.THREADS);
        assertEquals(-10.0, th.number(Loop.MAIN_PRIORITY), 0);
        assertEquals(0.0, th.number(Loop.WORKER_PRIORITY), 0);
        assertEquals("/background", th.text(Loop.WORKER_CGROUP));
        assertFalse(out, out.contains("differs"));
    }

    // ------------------------------------------------------------------------------------------------------- FL-03

    @Test
    public void fl03RowsAsFieldLabWritesThem() throws IOException {
        assertEquals(CardFormat.FL03_K7_GRID, PathfinderKernel.gridBuild().id());
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL03, 16);
        for (int run = 0; run < 3; run++) {
            w.row();
            w.set(0, "K7").set(1, run).set(2, 300L).set(3, 300 * 4 * MS).set(4, -1L); // no meter on the hub
            w.row();
            w.set(0, CardFormat.FL03_K7_GRID).set(1, run).set(2, 650L).set(3, 650 * 2 * MS).set(4, -1L);
        }
        save(w, header(CardFormat.FL03, 1, "partial", CardFormat.H_CHECKSUMS, "K7", CardFormat.H_DROPPED_ROWS, "5",
                CardFormat.H_END, "stopped: B"));

        FieldLabData.Section s = analyze(CardFormat.FL03);
        FieldLabData.Section k7 = s.child(Cpu.K7);
        assertEquals("ns per build, not per run", 2.0, k7.number(Cpu.K7_GRID_BUILD_MS), 1e-9);
        assertEquals(4.0, k7.number(Cpu.K7_CALL_MS), 1e-9);
        assertFalse("bytes -1 means no meter", k7.has(Cpu.K7_BYTES_PER_CALL));
        assertTrue(out, out.contains("checksums differ"));
        assertTrue(out, out.contains("5 rows lost to a full buffer"));
        assertTrue(out, out.contains("ended early (stopped: B)"));
    }

    // ------------------------------------------------------------------------------------------------------- FL-09

    private static void fl09(CsvTable.Writer w, String part, double dps, long i, long readNs, long frame, long n,
            long id, double tx) {
        w.row();
        // valid is the frame's flag (1 here even for a frame with no tag): the id decides.
        w.set(0, part).set(1, dps).set(2, i).set(3, readNs).set(8, frame).set(9, n).set(13, 1L).set(10, id);
        if (id >= 0) {
            w.set(11, tx).set(12, 0.0);
        }
    }

    @Test
    public void fl09RowsAsFieldLabWritesThem() throws IOException {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL09, 64);
        // Part c1: 11 frames 100 ms apart, then part c4 with one frame that saw only 3 of the 4 tags.
        for (int f = 0; f <= 10; f++) {
            fl09(w, CardFormat.FL09_PART_C + 1, 0, f, f * 100 * MS, f, 1, 7, 1);
        }
        for (int f = 0; f <= 10; f++) {
            for (int k = 0; k < (f == 5 ? 3 : 4); k++) {
                fl09(w, CardFormat.FL09_PART_C + 4, 0, f, 5000 * MS + f * 50 * MS, 100 + f, f == 5 ? 3 : 4, 7 + k, 1);
            }
        }
        // Part d at 30 deg/s: 4 frames, one with no tag (id -1, the frame's own valid flag aside).
        long[] ids = {5, 5, CardFormat.FL09_NO_TAG, 5};
        for (int f = 0; f < ids.length; f++) {
            fl09(w, CardFormat.FL09_PART_D, 30, f, 9000 * MS + f * 20 * MS, 200 + f, ids[f] < 0 ? 0 : 1, ids[f],
                    f);
        }
        save(w, header(CardFormat.FL09, 1, CardFormat.FL09_PART_C, CardFormat.H_PIPELINE, "0"));

        FieldLabData.Section s = analyze(CardFormat.FL09);
        assertNoUnknownRows();
        FieldLabData.Section fps = s.child(Limelight.FPS);
        assertEquals(10.0, fps.number(Limelight.TAGS1), 1e-9);
        assertEquals("the step's count groups the frames", 20.0, fps.number(Limelight.TAGS4), 1e-9);
        assertEquals(0.75, s.child(Limelight.TURN).child("30").number(Limelight.DETECT_RATE), 1e-9);
    }

    @Test
    public void fl09PartDIsFiledByTheRateReachedAndOnlyInView() throws IOException {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL09, 64);
        // Nominal 180 deg/s, but the robot only reached about 90: those frames are filed under 90. One frame with no tag
        // out of view (offDeg 25 over inViewDeg 20) is not a miss; one at a reversal (5 deg/s) is between rates.
        double[][] frames = {{88, 0}, {92, 5}, {90, -10}, {91, 25}, {5, 15}, {89, 12}};
        long[] ids = {5, 5, 5, CardFormat.FL09_NO_TAG, 5, CardFormat.FL09_NO_TAG};
        for (int f = 0; f < frames.length; f++) {
            fl09(w, CardFormat.FL09_PART_D, 180, f, 9000 * MS + f * 20 * MS, 300 + f, ids[f] < 0 ? 0 : 1, ids[f], f);
            w.set(14, frames[f][0]).set(15, frames[f][1]);
        }
        save(w, header(CardFormat.FL09, 1, CardFormat.FL09_PART_D, CardFormat.H_PIPELINE, "0",
                CardFormat.H_IN_VIEW_DEG, "20.0"));

        FieldLabData.Section s = analyze(CardFormat.FL09);
        assertNoUnknownRows();
        FieldLabData.Section turn = s.child(Limelight.TURN);
        assertEquals("4 in-view reads at about 90 deg/s, one with no tag", 0.75, turn.child("90").number(
                Limelight.DETECT_RATE), 1e-9);
        assertNull("nothing was filed under the rate never reached", turn.child("180"));
        assertTrue(out, out.contains("turn 180 deg/s: no read within 10% of it"));
        assertTrue(out, out.contains("1 reads outside the view and 1 between rates left out"));
    }

    // ------------------------------------------------------------------------------------------------------- FL-15

    @Test
    public void fl15RowsAsFieldLabWritesThem() throws IOException {
        for (int size = 0; size < 2; size++) {
            CsvTable.Writer w = CardFormat.writer(CardFormat.FL15, 8);
            for (int i = 0; i < 3; i++) {
                w.row();
                w.set(0, FieldLabKeys.Sd.GOOD).set(1, i).set(2, i * 60_000 * MS).set(3, 600L * (size + 1))
                        .set(4, MS).set(5, i == 2 ? 30 * MS : 0L);
            }
            save(w, header(CardFormat.FL15, size + 1, FieldLabKeys.Sd.GOOD + "/" + 600 * (size + 1),
                    CardFormat.H_RECORD_BYTES, Integer.toString(600 * (size + 1)), CardFormat.H_RECORDS_DROPPED,
                    size == 0 ? "0" : "7"));
        }
        FieldLabData.Section s = analyze(CardFormat.FL15);
        assertNoUnknownRows();
        FieldLabData.Section good = s.child(FieldLabKeys.Sd.GOOD);
        assertEquals("one file per record size, pooled", 6, good.dist(FieldLabKeys.Sd.WRITE_MS).n);
        assertEquals("fsync 0 means the pass did not sync", 2, good.dist(FieldLabKeys.Sd.FSYNC_MS).n);
        assertEquals("2 stalls over 4 minutes of run time", 0.5, good.number(FieldLabKeys.Sd.STALLS_PER_MIN), 1e-9);
        assertTrue(out, out.contains("dropped 7 records"));
    }

    // ------------------------------------------------------------------------------------------------------- FL-16

    private static void fl16(CsvTable.Writer w, long step, long trial, String key, String value) {
        w.row();
        w.set(0, step).set(1, trial).set(2, key).set(3, value);
    }

    @Test
    public void fl16RowsAsFieldLabWritesThem() throws IOException {
        CsvTable.Writer w = CardFormat.writer(CardFormat.FL16, 64);
        fl16(w, 1, 0, Pinpoint.FIRMWARE, "3");
        fl16(w, 1, 0, Pinpoint.CRC_ON, "true");
        fl16(w, 2, 0, Pinpoint.RESET_MS, "100");
        fl16(w, 2, 1, Pinpoint.RESET_MS, "120 " + CardFormat.FL16_NO_CALIBRATING_SEEN);
        fl16(w, 2, 2, Pinpoint.RESET_MS, CardFormat.FL16_TIMEOUT);
        fl16(w, 3, 0, Pinpoint.HEADING_AFTER_RECALIBRATE, Pinpoint.KEPT);
        fl16(w, 3, 1, Pinpoint.HEADING_AFTER_RECALIBRATE, "other 45");
        fl16(w, 4, 0, CardFormat.FL16_STATUS_AT_WRITE, "CALIBRATING");
        fl16(w, 4, 0, Pinpoint.WRITE_DURING_CALIBRATING, Pinpoint.DROPPED);
        fl16(w, 5, 0, CardFormat.FL16_X_OFFSET_BEFORE, "12");
        fl16(w, 5, 0, Pinpoint.AFTER_POWER_CYCLE, Pinpoint.SETTINGS_LOST);
        fl16(w, 6, 0, CardFormat.FL16_HAND_RATE_TICKS_PER_S, "2000");
        fl16(w, 6, 0, CardFormat.FL16_DRIFT_DEG_PER_S, "1");
        fl16(w, 7, 0, Pinpoint.BAD_READ_FAULT, "12");
        fl16(w, 7, 0, Pinpoint.ZERO_POSE, "0");
        fl16(w, 7, 0, CardFormat.FL16_READS, "40");
        fl16(w, 8, 0, Pinpoint.IMU_DRIFT_DEG + "." + Pinpoint.S30, "1");
        fl16(w, 8, 0, CardFormat.FL16_PINPOINT_DRIFT_DEG + "." + Pinpoint.S30, "2");
        fl16(w, 8, 0, Pinpoint.IMU_DRIFT_DEG + "." + Pinpoint.S150, "3");
        fl16(w, 8, 0, CardFormat.FL16_MOVED, "false");
        save(w, header(CardFormat.FL16, 1, "all", CardFormat.H_END, CardFormat.H_END_DONE));

        FieldLabData.Section s = analyze(CardFormat.FL16);
        assertFalse(out, out.contains("unknown"));
        assertEquals("a timeout is not a time; a noted time still counts", 2, s.dist(Pinpoint.RESET_MS).n);
        assertTrue(out, out.contains(CardFormat.FL16_NO_CALIBRATING_SEEN));
        assertEquals(1.0, s.child(Pinpoint.HEADING_AFTER_RECALIBRATE).number(Pinpoint.KEPT), 0);
        FieldLabData.Section unplug = s.child(Pinpoint.UNPLUG_WITH_CRC);
        assertEquals(12.0, unplug.number(Pinpoint.BAD_READ_FAULT), 0);
        assertEquals(0.0, unplug.number(Pinpoint.ZERO_POSE), 0);
        FieldLabData.Section drift = s.child(Pinpoint.IMU_DRIFT_DEG);
        assertEquals(1.0, drift.number(Pinpoint.S30), 1e-9);
        assertEquals(3.0, drift.number(Pinpoint.S150), 1e-9);
        assertFalse("step 6's rows are context until the per-degree figure is defined",
                s.has(Pinpoint.TURN_DURING_ZERO));
        assertTrue(out, out.contains("context step 6"));
    }

    // ------------------------------------------------------------------------------------------------------ files

    private static void write(File f, String text) throws IOException {
        Writer w = new OutputStreamWriter(new FileOutputStream(f), UTF8);
        try {
            w.write(text);
        } finally {
            w.close();
        }
    }

    private static void delete(File f) {
        File[] kids = f.listFiles();
        if (kids != null) {
            for (File k : kids) {
                delete(k);
            }
        }
        f.delete();
    }
}
