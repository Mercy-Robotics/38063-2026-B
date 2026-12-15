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
import java.math.BigDecimal;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * FieldLabAnalyze on the synthetic card fixtures in {@code shared/fieldmath/src/test/resources/fieldlab/cards/}
 * (M2-PLAN.md 1.1, 5.3): each card gives known numbers. The fixture numbers are synthetic and round, never field
 * dimensions or team measurements. FL-10's card file is made here from {@link TagSolve#cameraSpace} (its camera-space
 * numbers are long decimals, which the public-repo guard would read as possible field numbers); its tape-sheet files
 * are committed.
 */
public class FieldLabAnalyzeTest {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final String EMPTY = "{\"schema\": 1, \"note\": \"synthetic\", \"values\": {}}\n";

    private File tmp;
    private File data;
    private String out;

    @Before
    public void setUp() throws IOException {
        tmp = File.createTempFile("fieldlab-analyze", "");
        assertTrue(tmp.delete());
        assertTrue(tmp.mkdirs());
        data = new File(tmp, "fieldlab.json");
        write(data, EMPTY);
    }

    @After
    public void tearDown() {
        delete(tmp);
    }

    // ------------------------------------------------------------------------------------------------------ helpers

    static File cards() {
        File d = new File(System.getProperty("user.dir", ".")).getAbsoluteFile();
        while (d != null) {
            File f = new File(d, "shared/fieldmath/src/test/resources/fieldlab/cards");
            if (f.isDirectory()) {
                return f;
            }
            d = d.getParentFile();
        }
        throw new IllegalStateException("fixture folder shared/fieldmath/src/test/resources/fieldlab/cards not found");
    }

    private int run(String card, String... more) {
        List<String> args = new ArrayList<String>(Arrays.asList("--card", card, "--date", "2027-01-10", "--by", "ZZ",
                "--field", "test", "--data", data.getPath()));
        args.addAll(Arrays.asList(more));
        ByteArrayOutputStream buf = new ByteArrayOutputStream();
        int code = FieldLabAnalyze.run(args.toArray(new String[0]), new PrintStream(buf, true));
        out = new String(buf.toByteArray(), UTF8);
        return code;
    }

    private FieldLabData.Section analyze(String card, String... runs) throws IOException {
        List<String> args = new ArrayList<String>();
        for (String r : runs) {
            args.add("--runs");
            args.add(r);
        }
        assertEquals(out, 0, run(card, args.toArray(new String[0])));
        FieldLabData d = FieldLabData.load(data);
        FieldLabData.Section s = d.section(FieldLabAnalyze.analyzer(card).section());
        assertNotNull(out, s);
        return s;
    }

    private FieldLabData.Section analyze(String card) throws IOException {
        return analyze(card, new File(cards(), card).getPath());
    }

    private static double p(Object dist, String key) {
        return ((BigDecimal) ((Map<?, ?>) dist).get(key)).doubleValue();
    }

    private static double num(Object v) {
        return ((BigDecimal) v).doubleValue();
    }

    private static Object at(Map<?, ?> m, String... path) {
        Object v = m;
        for (String k : path) {
            v = ((Map<?, ?>) v).get(k);
        }
        return v;
    }

    @SuppressWarnings("unchecked")
    private Map<String, Object> raw(FieldLabData.Section s) throws IOException {
        Map<String, Object> root = FieldLabData.load(data).root();
        return (Map<String, Object>) ((Map<String, Object>) root.get("values")).get(s.path());
    }

    // ------------------------------------------------------------------------------------------------- the cards

    @Test
    public void fl01CostsTwoDaysAndFlags() throws IOException {
        FieldLabData.Section s = analyze("FL-01");
        Distribution bulk = s.dist("bulkCH");
        assertEquals(6, bulk.n);
        assertEquals(2.0, bulk.p50, 0);
        assertEquals(4.0, bulk.p95, 0);
        assertEquals(4.0, bulk.max, 0);
        assertEquals(2.33, bulk.mean, 0);
        assertEquals(0.1, bulk.binWidth, 0);
        assertEquals(200, bulk.binCount());
        assertEquals(5, bulk.bin(20));
        assertEquals(1, bulk.bin(40));
        assertEquals(0.5, s.dist("writeServo").p50, 0);
        assertNull(s.dist("bulkEH"));
        Map<String, Object> m = raw(s);
        assertEquals(3.0, p(at(m, "rev2mGetDistance", "back2back"), "p50"), 0);
        assertEquals(1.0, p(at(m, "rev2mGetDistance", "gap50"), "p50"), 0);
        assertEquals(250.0, p(at(m, "ehTimeout", "bulk"), "p50"), 0);
        assertEquals(10.0, num(at(m, "ehTimeout", "bulk", "binWidth")), 0);
        assertEquals(1500.0, p(at(m, "ehTimeout", "reconnect"), "p50"), 0);
        assertEquals(Boolean.FALSE, at(m, "ehTimeout", "sideThreadStallsCH"));
        assertEquals(50.0, p(at(m, "i2cFail", "pinpoint", "ms"), "p50"), 0);
        assertEquals("exception", at(m, "i2cFail", "pinpoint", "reported"));
        assertEquals(Boolean.TRUE, m.get("overCurrentBitInBulk"));
        assertEquals("synthetic note", m.get("rev2mNote"));
        // The two-day repeat: writeServo doubled from one day to the next.
        assertTrue(out, out.contains("WARN writeServo on 20270110: p50 1 ms against 0.5 ms on 20270103"));
        assertFalse(out, out.contains("WARN bulkCH"));
        // meta: both raw files with their hashes, the header facts, the CLI facts.
        FieldLabData.Meta meta = s.meta();
        assertEquals("2027-01-10", meta.date());
        assertEquals("ZZ", meta.by());
        assertEquals("test", meta.field());
        assertEquals("FL-01/1", meta.method());
        assertEquals("12.0", meta.sdk());
        assertEquals("1.8.2", meta.hub());
        assertEquals("0000000", meta.fieldlab());
        assertEquals(16, meta.samples());
        List<String[]> rawFiles = meta.raw();
        assertEquals(2, rawFiles.size());
        assertEquals("FL-01_20270103_1.csv", rawFiles.get(0)[0]);
        assertEquals(64, rawFiles.get(0)[1].length());
        // A second run against the stored section warns per kind that moved over 20%.
        File day2 = new File(tmp, "day2");
        assertTrue(day2.mkdirs());
        write(new File(day2, "FL-01_20270117_1.csv"), read(new File(cards(), "FL-01/FL-01_20270103_1.csv"))
                .replace("cost,bulkCH,3,4000000,", "cost,bulkCH,3,4000000,\ncost,bulkCH,4,4000000,\n"
                        + "cost,bulkCH,5,4000000,\ncost,bulkCH,6,4000000,"));
        analyze("FL-01", day2.getPath());
        assertTrue(out, out.contains("WARN bulkCH: p50 4 ms against 2 ms in fieldlab.json"));
        assertTrue(out, out.contains("Changes against fieldlab.json:"));
    }

    @Test
    public void fl02LoopFloorSpikesGcWorkerThreadsFirstTwoSeconds() throws IOException {
        FieldLabData.Section s = analyze("FL-02");
        Map<String, Object> m = raw(s);
        assertEquals(2.0, p(at(m, "empty", "laptop"), "p50"), 0);
        assertEquals(1.0, num(at(m, "empty", "laptop", "binWidth")), 0);
        assertEquals(2.0, s.number("floorMs"), 0);
        assertEquals(10.0, p(at(m, "quiet", "laptop"), "p50"), 0);
        assertEquals(25.0, p(at(m, "quiet", "laptop"), "max"), 0);
        assertEquals(12.0, p(at(m, "busy", "competition"), "p50"), 0);
        assertNull(at(m, "busy", "laptop"));
        assertEquals(8.0, num(at(m, "spikes", "thresholdMs")), 0);
        assertEquals(0.1, num(at(m, "spikes", "ratePerLoop")), 0);
        assertEquals(15.0, p(at(m, "spikes", "sizeMs"), "p50"), 0);
        assertEquals(4.0, p(at(m, "gc", "pauseMs"), "p50"), 0);
        assertEquals(5.0, p(at(m, "gc", "pauseMs"), "max"), 0);
        assertEquals(1.0, num(at(m, "gc", "overrunsNearGc")), 0);
        assertEquals(3.0, p(at(m, "worker", "planMs"), "p50"), 0);
        assertEquals(7.0, p(at(m, "worker", "pathfinderMs"), "p50"), 0);
        assertEquals("/top-app", at(m, "threads", "mainCgroup"));
        assertEquals("/background", at(m, "threads", "workerCgroup"));
        assertEquals(-10.0, num(at(m, "threads", "mainPriority")), 0);
        assertEquals(0.0, num(at(m, "threads", "workerPriority")), 0);
        assertEquals(15.0, p(at(m, "firstTwoS", "warm"), "p50"), 0);
        assertEquals(30.0, p(at(m, "firstTwoS", "cold"), "p50"), 0);
        assertEquals(19, s.meta().samples());
    }

    @Test
    public void fl03KernelNsSpreadAndK7() throws IOException {
        FieldLabData.Section s = analyze("FL-03");
        Map<String, Object> m = raw(s);
        assertEquals(100000.0, num(at(m, "hubNsPerCall", "K1")), 0);
        assertEquals(10.0, num(at(m, "spreadPct", "K1")), 0);
        assertEquals(1000.0, num(at(m, "hubNsPerCall", "K2")), 0);
        assertEquals(20.0, num(at(m, "spreadPct", "K2")), 0);
        assertTrue(out, out.contains("WARN K2: run spread 20% is over 10%"));
        assertFalse(out, out.contains("WARN K1"));
        assertEquals(30.0, num(at(m, "k7", "gridBuildMs")), 0);
        assertEquals(5.0, num(at(m, "k7", "callMs")), 0);
        assertEquals(2000.0, num(at(m, "k7", "bytesPerCall")), 0);
        assertEquals(5000000.0, num(at(m, "hubNsPerCall", "K7")), 0);
        assertNull(at(m, "hubNsPerCall", "K3"));
    }

    @Test
    public void fl09LatencySplitsGapFpsAndTurns() throws IOException {
        FieldLabData.Section s = analyze("FL-09");
        Map<String, Object> m = raw(s);
        assertEquals(3, num(at(m, "latencyMs", "capture", "n")), 0);
        assertEquals(10.0, p(at(m, "latencyMs", "capture"), "p50"), 0);
        assertEquals(20.0, p(at(m, "latencyMs", "targeting"), "p50"), 0);
        assertEquals(5.0, p(at(m, "latencyMs", "staleness"), "p50"), 0);
        assertEquals(35.0, p(at(m, "latencyMs", "total"), "p50"), 0);
        assertEquals(0.5, p(m.get("captureFormGapMs"), "p50"), 0);
        assertEquals(10.0, num(at(m, "fps", "tags1")), 0);
        assertEquals(20.0, num(at(m, "fps", "tags2")), 0);
        assertNull(at(m, "fps", "tags4"));
        assertEquals(0.8, num(at(m, "turn", "30", "detectRate")), 0);
        assertEquals(0.289, num(at(m, "turn", "30", "bearingSigmaDeg")), 0);
        assertEquals(0.5, num(at(m, "turn", "60", "detectRate")), 0);
        assertNull(at(m, "turn", "60", "bearingSigmaDeg"));
    }

    @Test
    public void fl10TagsRowFitIdOrderTapeAndMount() throws IOException {
        File runs = new File(tmp, "fl10");
        assertTrue(runs.mkdirs());
        for (String f : new String[]{"FL-10_poses.csv", "FL-10_camera.csv", "FL-10_tape.csv"}) {
            write(new File(runs, f), read(new File(cards(), "FL-10/" + f)));
        }
        write(new File(runs, "FL-10_20270103_1.csv"), fl10Card(new File(cards(), "FL-10/FL-10_poses.csv")));
        FieldLabData.Section s = analyze("FL-10", runs.getPath());
        Map<String, Object> m = raw(s);
        // Tag 12 (audUp, raised audience CELL) and tag 21 (lowered rear CELL in audUp).
        assertEquals(-60.0, num(at(m, "red", "audUp", "12", "alongMm")), 0);
        assertEquals(400.0, num(at(m, "red", "audUp", "12", "outMm")), 0);
        assertEquals(1200.0, num(at(m, "red", "audUp", "12", "zMm")), 0);
        assertEquals(12.0, num(at(m, "red", "audUp", "12", "views")), 0);
        assertEquals(0.0, num(at(m, "red", "audUp", "12", "residualMm")), 0);
        assertEquals(900.0, num(at(m, "red", "audUp", "21", "zMm")), 0);
        assertEquals(-180.0, num(at(m, "red", "rearUp", "21", "alongMm")), 0);
        assertNull(m.get("blue"));
        List<?> up = (List<?>) at(m, "rowFit", "tagRowUp");
        assertEquals(400.0, num(up.get(0)), 0);
        assertEquals(1200.0, num(up.get(1)), 0);
        List<?> down = (List<?>) at(m, "rowFit", "tagRowDown");
        assertEquals(400.0, num(down.get(0)), 0);
        assertEquals(900.0, num(down.get(1)), 0);
        List<?> along = (List<?>) at(m, "rowFit", "offsetAlong");
        assertEquals(60.0, num(along.get(0)), 0);
        assertEquals(180.0, num(along.get(1)), 0);
        assertEquals("[11, 12, 13, 14]", FieldLabJson.write(at(m, "idOrder", "redAud")));
        assertEquals("[21, 22, 23, 24]", FieldLabJson.write(at(m, "idOrder", "redRear")));
        Distribution tape = s.dist("tapeCheckMm");
        assertEquals(2, tape.n);
        assertTrue(tape.max < 1);
        assertEquals(1.0, tape.binWidth, 0);
        assertEquals(2.0, num(at(m, "mount", "yawDeg")), 0.02);
        assertEquals(150.0, num(at(m, "mount", "forwardMm")), 0);
        assertEquals(-30.0, num(at(m, "mount", "leftMm")), 0);
        assertEquals(250.0, num(at(m, "mount", "upMm")), 0);
        assertEquals(15.0, num(at(m, "mount", "pitchDeg")), 0);
        assertFalse(out, out.contains("WARN"));
        assertEquals(4, s.meta().raw().size());
        assertEquals(120, s.meta().samples());
    }

    @Test
    public void fl10WarnsOnABadTapeCheck() throws IOException {
        File runs = new File(tmp, "fl10");
        assertTrue(runs.mkdirs());
        write(new File(runs, "FL-10_poses.csv"), read(new File(cards(), "FL-10/FL-10_poses.csv")));
        write(new File(runs, "FL-10_camera.csv"), read(new File(cards(), "FL-10/FL-10_camera.csv")));
        write(new File(runs, "FL-10_tape.csv"), "hive,hiveState,id,dxMm,dyMm,zMm\nred,audUp,12,-60,-400,1220\n");
        write(new File(runs, "FL-10_20270103_1.csv"), fl10Card(new File(cards(), "FL-10/FL-10_poses.csv")));
        analyze("FL-10", runs.getPath());
        assertTrue(out, out.contains("WARN tape check: red audUp tag 12 is 20 mm from its tape"));
    }

    @Test
    public void fl15StallsPerCase() throws IOException {
        FieldLabData.Section s = analyze("FL-15");
        Map<String, Object> m = raw(s);
        assertEquals(1.0, p(at(m, "good", "writeMs"), "p50"), 0);
        assertEquals(30.0, p(at(m, "good", "writeMs"), "max"), 0);
        assertEquals(5.0, p(at(m, "good", "fsyncMs"), "p50"), 0);
        assertEquals(30.0, num(at(m, "good", "longestMs")), 0);
        assertEquals(2.0, num(at(m, "good", "stallsPerMin")), 0);
        assertNull(m.get("slow"));
    }

    @Test
    public void fl16PinpointFacts() throws IOException {
        FieldLabData.Section s = analyze("FL-16");
        Map<String, Object> m = raw(s);
        assertEquals("3", m.get("firmware"));
        assertEquals(Boolean.TRUE, m.get("crcOn"));
        assertEquals(100.0, p(m.get("resetMs"), "p50"), 0);
        assertEquals(300.0, p(m.get("recalibrateMs"), "p50"), 0);
        assertEquals(2.0, num(at(m, "headingAfterRecalibrate", "kept")), 0);
        assertEquals(1.0, num(at(m, "headingAfterRecalibrate", "zeroed")), 0);
        assertEquals(0.0, num(at(m, "writeDuringCalibrating", "kept")), 0);
        assertEquals(1.0, num(at(m, "writeDuringCalibrating", "dropped")), 0);
        assertEquals(1.0, num(at(m, "afterPowerCycle", "settingsLost")), 0);
        assertEquals(0.03, num(m.get("turnDuringZeroDegPerDeg")), 0);
        assertEquals(1.0, num(at(m, "unplugWithCrc", "badReadFault")), 0);
        assertEquals(0.0, num(at(m, "unplugWithCrc", "zeroPose")), 0);
        assertEquals(0.1, num(at(m, "imuDriftDeg", "s30")), 0);
        assertEquals(0.5, num(at(m, "imuDriftDeg", "s150")), 0);
    }

    // ------------------------------------------------------------------------------------------- the command itself

    @Test
    public void dryRunPrintsTheSectionAndWritesNothing() throws IOException {
        File preview = new File(tmp, "preview.json");
        assertEquals(out, 0, run("FL-03", "--runs", new File(cards(), "FL-03").getPath(), "--dry-run",
                "--preview", preview.getPath()));
        assertEquals(EMPTY, read(data));
        assertTrue(out, out.contains("\"cpuFactor\": {"));
        assertTrue(out, out.contains("dry run:"));
        assertNotNull(FieldLabData.load(preview).section("cpuFactor"));
    }

    @Test
    public void otherSectionsAreKeptAndOutputIsDeterministic() throws IOException {
        analyze("FL-16");
        String pinpoint = FieldLabJson.write(raw(FieldLabData.load(data).section("pinpointFacts")));
        analyze("FL-03");
        String afterTwo = read(data);
        assertEquals(pinpoint, FieldLabJson.write(raw(FieldLabData.load(data).section("pinpointFacts"))));
        assertEquals(Arrays.asList("pinpointFacts", "cpuFactor"), FieldLabData.load(data).sectionNames());
        assertTrue(afterTwo.startsWith("{\"schema\": 1, \"note\": \"synthetic\", \"values\": {"));
        // Same inputs, same bytes.
        analyze("FL-03");
        assertEquals(afterTwo, read(data));
    }

    @Test
    public void badArgumentsFail() {
        String dir = new File(cards(), "FL-03").getPath();
        assertEquals(1, FieldLabAnalyze.run(new String[]{"--card", "FL-03", "--runs", dir, "--date", "2027-01-10",
                "--by", "Zz", "--field", "test", "--data", data.getPath()}, new PrintStream(new ByteArrayOutputStream())));
        assertEquals(1, FieldLabAnalyze.run(new String[]{"--card", "FL-03", "--runs", dir, "--date", "01/10/2027",
                "--by", "ZZ", "--field", "test", "--data", data.getPath()}, new PrintStream(new ByteArrayOutputStream())));
        assertEquals(1, FieldLabAnalyze.run(new String[]{"--card", "FL-99", "--runs", dir, "--date", "2027-01-10",
                "--by", "ZZ", "--field", "test", "--data", data.getPath()}, new PrintStream(new ByteArrayOutputStream())));
        assertEquals(1, run("FL-03", "--runs", new File(cards(), "FL-16").getPath()));
        assertTrue(out, out.contains("no FL-03_"));
        assertEquals(1, run("FL-10", "--runs", new File(cards(), "FL-03").getPath()));
    }

    // ------------------------------------------------------------------------------------------------ FL-10 views

    /** The FL-10 card file for the committed poses: 2 frames per pose of each tag, rounded to 0.1 mm. */
    static String fl10Card(File poses) throws IOException {
        TagSolve.Mount mount = new TagSolve.Mount(150, -30, 250, 15, 0, 2.0);
        StringBuilder b = new StringBuilder("# card=FL-10\n# method=FL-10/1\n# fieldlab=0000000\n# sdk=12.0\n"
                + "# hub=1.8.2\n# run=1\n# start=2027-01-03T13:00:00\n# mode=read\n"
                + "pose,hive,hiveState,frame,readNs,frameKey,id,camX,camY,camZ,camRoll,camPitch,camYaw\n");
        long read = 1000000000L;
        int frameKey = 100;
        String[] lines = read(poses).split("\n");
        for (int i = 1; i < lines.length; i++) {
            String[] c = lines[i].split(",");
            int pose = Integer.parseInt(c[0]);
            String state = c[2];
            double dx = Double.parseDouble(c[3]);
            double dy = Double.parseDouble(c[4]);
            double heading = Double.parseDouble(c[5]);
            // The camera sees the CELL on its own side: tags 11 to 14 (audience, y below 0) or 21 to 24 (rear),
            // at 1200 mm on the raised CELL and 900 mm on the lowered one.
            boolean audSide = dy < 0;
            boolean raised = audSide == state.equals("audUp");
            double y = audSide ? -400 : 400;
            double z = raised ? 1200 : 900;
            for (int f = 0; f < 2; f++) {
                frameKey++;
                read += 20000000L;
                for (int t = 0; t < 4; t++) {
                    double[] cam = TagSolve.cameraSpace(new double[]{-180 + 120 * t, y, z}, dx, dy, heading, mount);
                    b.append(String.format(Locale.ROOT, "%d,%s,%s,%d,%d,%d,%d,%.4f,%.4f,%.4f,0.0,0.0,0.0\n", pose, c[1],
                            state, f, read, frameKey, (audSide ? 11 : 21) + t, cam[0], cam[1], cam[2]));
                }
            }
        }
        return b.toString();
    }

    // --------------------------------------------------------------------------------------------------- file help

    static String read(File f) throws IOException {
        return new String(CardRun.readBytes(f), UTF8).replace("\r\n", "\n");
    }

    static void write(File f, String text) throws IOException {
        Writer w = new OutputStreamWriter(new FileOutputStream(f), UTF8);
        try {
            w.write(text);
        } finally {
            w.close();
        }
    }

    static void delete(File f) {
        File[] kids = f.listFiles();
        if (kids != null) {
            for (File k : kids) {
                delete(k);
            }
        }
        f.delete();
    }
}
