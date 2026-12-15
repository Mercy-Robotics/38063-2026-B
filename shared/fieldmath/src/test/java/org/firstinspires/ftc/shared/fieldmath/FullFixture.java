package org.firstinspires.ftc.shared.fieldmath;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Cpu;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Hive;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Limelight;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Meta;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Pinpoint;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Sd;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;

/**
 * The generator of {@code fieldlab/full-fixture.json} (M2-PLAN.md 3.5): every M2 section filled with clearly synthetic
 * numbers (round costs such as 2 ms, tag rows such as 400 mm; never a measurement or a field dimension). Each
 * distribution is built from samples placed so its p50, p95, p99, and max are exactly the round values given, so the
 * bins agree with the percentiles. {@code FullFixtureTest} keeps the resource equal to this output; regenerate with
 * {@code -PupdateGolden=full-fixture}. SHARED, ANALYZE, and SIM tests read the resource.
 */
final class FullFixture {
    static final String RESOURCE = "fieldlab/full-fixture.json";
    static final String NOTE = "Synthetic test fixture (M2-PLAN.md 3.5): every M2 section filled with round numbers that"
            + " are neither measurements nor field dimensions. Not data; never copy into data/fieldlab.json.";
    static final String DATE = "2027-01-03";

    private FullFixture() {
    }

    static String text() {
        return FieldLabJson.write(build()) + "\n";
    }

    static Map<String, Object> build() {
        Map<String, Object> values = new LinkedHashMap<String, Object>();
        values.put(FieldLabKeys.TX_COSTS, txCosts());
        values.put(FieldLabKeys.LOOP_PERIOD, loopPeriod());
        values.put(FieldLabKeys.CPU_FACTOR, cpuFactor());
        values.put(FieldLabKeys.LIMELIGHT, limelight());
        values.put(FieldLabKeys.HIVE_TAGS, hiveTags());
        values.put(FieldLabKeys.SD_STALL, sdStall());
        values.put(FieldLabKeys.PINPOINT_FACTS, pinpointFacts());
        Map<String, Object> root = new LinkedHashMap<String, Object>();
        root.put(FieldLabKeys.SCHEMA, BigDecimal.ONE);
        root.put(FieldLabKeys.NOTE, NOTE);
        root.put(FieldLabKeys.VALUES, values);
        return root;
    }

    /** The resource text from the test class path. */
    static String resource() throws IOException {
        InputStream in = FullFixture.class.getClassLoader().getResourceAsStream(RESOURCE);
        if (in == null) {
            throw new IOException("missing test resource " + RESOURCE);
        }
        try {
            return FieldLabData.readAll(in);
        } finally {
            in.close();
        }
    }

    /** The source file (for regeneration): walks up from the working folder to {@code shared/fieldmath}. */
    static File sourceFile() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null) {
            File f = new File(d, "shared/fieldmath/src/test/resources/" + RESOURCE);
            if (new File(d, "shared/fieldmath").isDirectory()) {
                return f;
            }
            d = d.getParentFile();
        }
        throw new IllegalStateException("shared/fieldmath not found above " + System.getProperty("user.dir"));
    }

    // ------------------------------------------------------------------------------------------------------ sections

    private static Map<String, Object> txCosts() {
        Map<String, Object> s = section("FL-01/1", "FL-01_20270103_1.csv", "FL-01_20270104_1.csv");
        double[][] kinds = {
                {2, 2.5, 3, 4}, {2.5, 3, 3.5, 5}, {1, 1.2, 1.5, 2}, {1.5, 2, 2.5, 3}, {1.5, 2, 2.5, 3},
                {1, 1.2, 1.5, 2}, {1.5, 2, 2.5, 3}, {1, 1.2, 1.5, 2}, {1.5, 2, 2.5, 3}, {1, 1.2, 1.5, 2},
                {1, 1.2, 1.5, 2}, {2, 2.5, 3, 4}, {1, 1.2, 1.5, 2}, {1, 1.2, 1.5, 2}};
        long samples = 0;
        for (int i = 0; i < Tx.KINDS.length; i++) {
            s.put(Tx.KINDS[i], cost(2000, kinds[i]));
            samples += 2000;
        }
        Map<String, Object> rev = obj();
        rev.put(Tx.BACK_TO_BACK, cost(2000, new double[]{30, 33, 35, 40}));
        rev.put(Tx.GAP20, cost(2000, new double[]{15, 20, 22, 25}));
        rev.put(Tx.GAP33, cost(2000, new double[]{2, 3, 4, 5}));
        rev.put(Tx.GAP50, cost(2000, new double[]{2, 3, 4, 5}));
        s.put(Tx.REV2M_GET_DISTANCE, rev);
        Map<String, Object> eh = obj();
        eh.put(Tx.EH_BULK, slow(100, 110, 120, 130, 140));
        eh.put(Tx.EH_SET_POWER, slow(100, 110, 120, 130, 140));
        eh.put(Tx.EH_RECONNECT, slow(1000, 1100, 1200, 1300, 1400));
        eh.put(Tx.EH_SIDE_THREAD_STALLS_CH, Boolean.FALSE);
        s.put(Tx.EH_TIMEOUT, eh);
        Map<String, Object> fail = obj();
        String[] reported = {Tx.REPORTED_ZEROS, Tx.REPORTED_STALE, Tx.REPORTED_EXCEPTION};
        for (int i = 0; i < Tx.FAIL_DEVICES.length; i++) {
            Map<String, Object> d = obj();
            d.put(Tx.FAIL_MS, slow(10, 20, 30, 40, 50));
            d.put(Tx.FAIL_REPORTED, reported[i]);
            fail.put(Tx.FAIL_DEVICES[i], d);
        }
        s.put(Tx.I2C_FAIL, fail);
        s.put(Tx.OVER_CURRENT_BIT_IN_BULK, Boolean.TRUE);
        setSamples(s, samples + 4 * 2000);
        return s;
    }

    private static Map<String, Object> loopPeriod() {
        Map<String, Object> s = section("FL-02/1", "FL-02_20270103_1.csv", "FL-02_20270103_2.csv");
        double[][][] mixes = {
                {{2, 3, 4, 10}, {2, 3, 4, 8}},
                {{14, 16, 20, 40}, {13, 15, 18, 35}},
                {{20, 24, 30, 60}, {19, 23, 28, 55}}};
        int[] n = {6000, 30000, 30000};
        long samples = 0;
        for (int m = 0; m < Loop.MIXES.length; m++) {
            Map<String, Object> v = obj();
            for (int k = 0; k < Loop.VARIANTS.length; k++) {
                v.put(Loop.VARIANTS[k], loop(n[m], mixes[m][k]));
                samples += n[m];
            }
            s.put(Loop.MIXES[m], v);
        }
        s.put(Loop.FLOOR_MS, FieldLabJson.ms(2));
        Map<String, Object> spikes = obj();
        spikes.put(Loop.SPIKE_THRESHOLD_MS, FieldLabJson.ms(8));
        spikes.put(Loop.SPIKE_RATE_PER_LOOP, FieldLabJson.ratio(0.003));
        spikes.put(Loop.SPIKE_SIZE_MS, loop(90, new double[]{12, 20, 25, 30}));
        s.put(Loop.SPIKES, spikes);
        Map<String, Object> gc = obj();
        gc.put(Loop.GC_PAUSE_MS, loop(40, new double[]{3, 6, 8, 10}));
        gc.put(Loop.GC_OVERRUNS_NEAR, FieldLabJson.count(2));
        s.put(Loop.GC, gc);
        Map<String, Object> worker = obj();
        worker.put(Loop.WORKER_PLAN_MS, loop(1200, new double[]{4, 6, 8, 12}));
        worker.put(Loop.WORKER_PATHFINDER_MS, loop(300, new double[]{5, 8, 10, 15}));
        s.put(Loop.WORKER, worker);
        Map<String, Object> threads = obj();
        threads.put(Loop.MAIN_CGROUP, "synthetic-main");
        threads.put(Loop.WORKER_CGROUP, "synthetic-worker");
        threads.put(Loop.MAIN_PRIORITY, FieldLabJson.count(0));
        threads.put(Loop.WORKER_PRIORITY, FieldLabJson.count(10));
        s.put(Loop.THREADS, threads);
        Map<String, Object> first = obj();
        first.put(Loop.WARM, loop(4000, new double[]{15, 20, 25, 40}));
        first.put(Loop.COLD, loop(4000, new double[]{18, 30, 45, 60}));
        s.put(Loop.FIRST_TWO_S, first);
        setSamples(s, samples);
        return s;
    }

    private static Map<String, Object> cpuFactor() {
        Map<String, Object> s = section("FL-03/1", "FL-03_20270103_1.csv");
        double[] hub = {200000, 800, 600, 50, 30000, 200000000, 3000000};
        double[] spread = {5, 4, 6, 3, 5, 2, 8};
        Map<String, Object> ns = obj();
        Map<String, Object> sp = obj();
        for (int i = 0; i < Cpu.KERNELS.length; i++) {
            ns.put(Cpu.KERNELS[i], FieldLabJson.ratio(hub[i]));
            sp.put(Cpu.KERNELS[i], FieldLabJson.ratio(spread[i]));
        }
        s.put(Cpu.HUB_NS_PER_CALL, ns);
        s.put(Cpu.SPREAD_PCT, sp);
        Map<String, Object> k7 = obj();
        k7.put(Cpu.K7_GRID_BUILD_MS, FieldLabJson.ms(1));
        k7.put(Cpu.K7_CALL_MS, FieldLabJson.ms(3));
        k7.put(Cpu.K7_BYTES_PER_CALL, FieldLabJson.ratio(100000));
        s.put(Cpu.K7, k7);
        s.put(Cpu.SURFACE_REBUILD_ESTIMATE_S, FieldLabJson.ratio(2));
        setSamples(s, 20 * Cpu.KERNELS.length);
        return s;
    }

    private static Map<String, Object> limelight() {
        Map<String, Object> s = section("FL-09/1", "FL-09_20270103_1.csv");
        Map<String, Object> lat = obj();
        double[][] parts = {{20, 25, 30, 40}, {5, 8, 10, 15}, {10, 15, 20, 30}, {35, 45, 55, 70}};
        for (int i = 0; i < Limelight.LATENCY_PARTS.length; i++) {
            lat.put(Limelight.LATENCY_PARTS[i], loop(3600, parts[i]));
        }
        s.put(Limelight.LATENCY_MS, lat);
        s.put(Limelight.CAPTURE_FORM_GAP_MS, loop(3600, new double[]{1, 2, 3, 5}));
        Map<String, Object> fps = obj();
        fps.put(Limelight.TAGS1, FieldLabJson.ratio(50));
        fps.put(Limelight.TAGS2, FieldLabJson.ratio(45));
        fps.put(Limelight.TAGS4, FieldLabJson.ratio(40));
        s.put(Limelight.FPS, fps);
        Map<String, Object> turn = obj();
        double[][] rates = {{1, 0.2}, {0.9, 0.4}, {0.8, 0.6}, {0.5, 1}};
        for (int i = 0; i < Limelight.TURN_RATES.length; i++) {
            Map<String, Object> t = obj();
            t.put(Limelight.DETECT_RATE, FieldLabJson.ratio(rates[i][0]));
            t.put(Limelight.BEARING_SIGMA_DEG, FieldLabJson.ratio(rates[i][1]));
            turn.put(Limelight.TURN_RATES[i], t);
        }
        s.put(Limelight.TURN, turn);
        setSamples(s, 3600 * 5);
        return s;
    }

    private static Map<String, Object> hiveTags() {
        Map<String, Object> s = section("FL-10/1", "FL-10_20270103_1.csv", CardFormat.FL10_POSES_FILE,
                CardFormat.FL10_CAMERA_FILE, CardFormat.FL10_TAPE_FILE);
        int[][] audIds = {{34, 35, 36, 37}, {38, 39, 40, 41}};
        int[][] rearIds = {{30, 31, 32, 33}, {42, 43, 44, 45}};
        double[] along = {-200, -100, 100, 200};
        int views = 0;
        for (int h = 0; h < Hive.HIVES.length; h++) {
            Map<String, Object> hive = obj();
            for (String state : Hive.STATES) {
                Map<String, Object> st = obj();
                boolean audUp = state.equals(Hive.AUD_UP);
                for (int cell = 0; cell < 2; cell++) {
                    boolean aud = cell == 0;
                    boolean up = aud == audUp;
                    int[] ids = aud ? audIds[h] : rearIds[h];
                    for (int t = 0; t < 4; t++) {
                        Map<String, Object> tag = obj();
                        tag.put(Hive.ALONG_MM, FieldLabJson.mm(along[t]));
                        tag.put(Hive.OUT_MM, FieldLabJson.mm(400));
                        tag.put(Hive.Z_MM, FieldLabJson.mm(up ? 1200 : 900));
                        tag.put(Hive.NORMAL_PITCH_DEG, FieldLabJson.ratio(up ? -45 : 45));
                        tag.put(Hive.VIEWS, FieldLabJson.count(40));
                        tag.put(Hive.RESIDUAL_MM, FieldLabJson.mm(1));
                        st.put(String.valueOf(ids[t]), tag);
                        views += 40;
                    }
                }
                hive.put(state, st);
            }
            s.put(Hive.HIVES[h], hive);
        }
        Map<String, Object> row = obj();
        row.put(Hive.TAG_ROW_UP, list(FieldLabJson.mm(400), FieldLabJson.mm(1200)));
        row.put(Hive.TAG_ROW_DOWN, list(FieldLabJson.mm(400), FieldLabJson.mm(900)));
        row.put(Hive.OFFSET_ALONG, list(FieldLabJson.mm(100), FieldLabJson.mm(200)));
        s.put(Hive.ROW_FIT, row);
        Map<String, Object> order = obj();
        int[][] cells = {audIds[0], rearIds[0], audIds[1], rearIds[1]};
        for (int c = 0; c < Hive.CELLS.length; c++) {
            List<Object> ids = new ArrayList<Object>();
            for (int id : cells[c]) {
                ids.add(FieldLabJson.count(id));
            }
            order.put(Hive.CELLS[c], ids);
        }
        s.put(Hive.ID_ORDER, order);
        s.put(Hive.TAPE_CHECK_MM, dist(64, new double[]{1, 2, 3, 4}, FieldLabKeys.MM_BIN, FieldLabKeys.MM_BINS));
        Map<String, Object> mount = obj();
        mount.put(Hive.MOUNT_YAW_DEG, FieldLabJson.ratio(0));
        mount.put(Hive.MOUNT_FORWARD_MM, FieldLabJson.mm(200));
        mount.put(Hive.MOUNT_LEFT_MM, FieldLabJson.mm(0));
        mount.put(Hive.MOUNT_UP_MM, FieldLabJson.mm(300));
        mount.put(Hive.MOUNT_PITCH_DEG, FieldLabJson.ratio(20));
        mount.put(Hive.MOUNT_ROLL_DEG, FieldLabJson.ratio(0));
        s.put(Hive.MOUNT, mount);
        setSamples(s, views);
        return s;
    }

    private static Map<String, Object> sdStall() {
        Map<String, Object> s = section("FL-15/1", "FL-15_20270103_1.csv", "FL-15_20270103_2.csv");
        Map<String, Object> good = obj();
        good.put(Sd.WRITE_MS, loop(30000, new double[]{0.5, 1, 2, 10}));
        good.put(Sd.FSYNC_MS, loop(600, new double[]{5, 10, 20, 50}));
        good.put(Sd.LONGEST_MS, FieldLabJson.ms(50));
        good.put(Sd.STALLS_PER_MIN, FieldLabJson.ratio(0.5));
        s.put(Sd.GOOD, good);
        Map<String, Object> slowCase = obj();
        slowCase.put(Sd.WRITE_MS, loop(30000, new double[]{1, 3, 8, 40}));
        slowCase.put(Sd.FSYNC_MS, loop(600, new double[]{10, 30, 60, 150}));
        slowCase.put(Sd.LONGEST_MS, FieldLabJson.ms(150));
        slowCase.put(Sd.STALLS_PER_MIN, FieldLabJson.ratio(3));
        s.put(Sd.SLOW, slowCase);
        setSamples(s, 2 * 30600);
        return s;
    }

    private static Map<String, Object> pinpointFacts() {
        Map<String, Object> s = section("FL-16/1", "FL-16_20270103_1.csv");
        s.put(Pinpoint.FIRMWARE, "synthetic-1");
        s.put(Pinpoint.CRC_ON, Boolean.TRUE);
        s.put(Pinpoint.RESET_MS, slow(200, 210, 220, 230, 240, 250, 260, 270, 280, 290));
        s.put(Pinpoint.RECALIBRATE_MS, slow(300, 310, 320, 330, 340, 350, 360, 370, 380, 390));
        s.put(Pinpoint.HEADING_AFTER_RECALIBRATE, counts(Pinpoint.KEPT, 0, Pinpoint.ZEROED, 10));
        s.put(Pinpoint.WRITE_DURING_CALIBRATING, counts(Pinpoint.KEPT, 5, Pinpoint.DROPPED, 5));
        s.put(Pinpoint.AFTER_POWER_CYCLE, counts(Pinpoint.SETTINGS_KEPT, 0, Pinpoint.SETTINGS_LOST, 10));
        s.put(Pinpoint.TURN_DURING_ZERO, FieldLabJson.ratio(0.5));
        s.put(Pinpoint.UNPLUG_WITH_CRC, counts(Pinpoint.BAD_READ_FAULT, 10, Pinpoint.ZERO_POSE, 0));
        Map<String, Object> drift = obj();
        drift.put(Pinpoint.S30, FieldLabJson.ratio(0.1));
        drift.put(Pinpoint.S150, FieldLabJson.ratio(0.5));
        s.put(Pinpoint.IMU_DRIFT_DEG, drift);
        setSamples(s, 80);
        return s;
    }

    // -------------------------------------------------------------------------------------------------------- helpers

    private static Map<String, Object> section(String method, String... rawFiles) {
        Map<String, Object> s = obj();
        Map<String, Object> meta = obj();
        meta.put(Meta.DATE, DATE);
        meta.put(Meta.BY, "AB");
        meta.put(Meta.FIELD, "shop");
        meta.put(Meta.METHOD, method);
        meta.put(Meta.SDK, "12.0");
        meta.put(Meta.HUB, "synthetic");
        meta.put(Meta.FIELDLAB, "0000000");
        meta.put(Meta.SAMPLES, BigDecimal.ZERO);
        List<Object> raw = new ArrayList<Object>();
        for (String f : rawFiles) {
            Map<String, Object> r = obj();
            r.put(Meta.RAW_FILE, f);
            r.put(Meta.RAW_SHA256, zeros(64));
            raw.add(r);
        }
        meta.put(Meta.RAW, raw);
        s.put(Meta.KEY, meta);
        return s;
    }

    @SuppressWarnings("unchecked")
    private static void setSamples(Map<String, Object> section, long n) {
        ((Map<String, Object>) section.get(Meta.KEY)).put(Meta.SAMPLES, FieldLabJson.count(n));
    }

    private static Map<String, Object> cost(int n, double[] p) {
        return dist(n, p, FieldLabKeys.COST_BIN_MS, FieldLabKeys.COST_BINS);
    }

    private static Map<String, Object> loop(int n, double[] p) {
        return dist(n, p, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS);
    }

    /** A distribution on the slow bins from these exact samples. */
    private static Map<String, Object> slow(double... samples) {
        return Distribution.fromSamples(samples, FieldLabKeys.SLOW_BIN_MS, FieldLabKeys.SLOW_BINS).toJson();
    }

    /**
     * {@code n} samples whose nearest-rank p50, p95, p99, and max are exactly {@code p[0..3]}: evenly spaced in
     * (0.8 p50, p50], (p50, p95], (p95, p99], and (p99, max], each segment ending on its value.
     */
    static Map<String, Object> dist(int n, double[] p, double binWidth, int bins) {
        return Distribution.fromSamples(samples(n, p), binWidth, bins).toJson();
    }

    static double[] samples(int n, double[] p) {
        int k50 = (int) Math.ceil(0.50 * n - 1e-9);
        int k95 = (int) Math.ceil(0.95 * n - 1e-9);
        int k99 = (int) Math.ceil(0.99 * n - 1e-9);
        double[] s = new double[n];
        fill(s, 0, k50, 0.8 * p[0], p[0]);
        fill(s, k50, k95, p[0], p[1]);
        fill(s, k95, k99, p[1], p[2]);
        fill(s, k99, n, p[2], p[3]);
        return s;
    }

    /** s[from..to) evenly over (lo, hi], the last exactly hi. */
    private static void fill(double[] s, int from, int to, double lo, double hi) {
        int m = to - from;
        for (int j = 0; j < m; j++) {
            s[from + j] = j == m - 1 ? hi : lo + (hi - lo) * (j + 1) / m;
        }
    }

    private static Map<String, Object> counts(String k1, int v1, String k2, int v2) {
        Map<String, Object> m = obj();
        m.put(k1, FieldLabJson.count(v1));
        m.put(k2, FieldLabJson.count(v2));
        return m;
    }

    private static Map<String, Object> obj() {
        return new LinkedHashMap<String, Object>();
    }

    private static List<Object> list(Object... v) {
        return new ArrayList<Object>(Arrays.asList(v));
    }

    private static String zeros(int n) {
        char[] c = new char[n];
        Arrays.fill(c, '0');
        return new String(c);
    }
}
