package org.firstinspires.ftc.shared.fieldmath.analyze;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Limelight;
import org.firstinspires.ftc.shared.fieldmath.Stats;

/**
 * FL-09 Limelight Latency to {@code limelight} (M2-PLAN.md 3.3, 3.4, 5.1; LOCALIZATION.md 8.3). Card rows
 * {@code part,turnDps,i,readNs,hubStampNs,captureMs,targetingMs,stalenessMs,frameKey,nTags,id,txDeg,tyDeg,valid,
 * measuredDps,offDeg}: one
 * row per tag per read (a read with no tag has one row with {@code valid} 0, or an {@code id} that is empty or
 * {@link CardFormat#FL09_NO_TAG}).
 * <ul>
 *   <li>Part {@code a}: per read, the capture, targeting, and staleness latencies and their total (Dists, 1 ms
 *   bins), and {@code captureFormGapMs}: |the hub-stamp capture time - the staleness capture time| (0.1 ms bins),
 *   {@code |hubStampNs - readNs + stalenessMs|}.</li>
 *   <li>Part {@code c}: frames per second with 1, 2, and 4 tags in view: new frames (distinct {@code frameKey}) over
 *   the time from the first to the last new frame. FIELDLAB writes the part as {@code c1}, {@code c2}, {@code c4} (the
 *   count the step asked for, which groups the frames); a plain {@code c} groups by {@code nTags}.</li>
 *   <li>Part {@code d}: per turn rate, the detection rate (reads with a valid tag over all reads) and the bearing
 *   noise: per tag id, the second difference of {@code txDeg} over consecutive new frames, whose standard deviation
 *   over the square root of 1.5 is the white-noise sigma (a steady turn cancels). A read is filed under the rate of
 *   {@link CardFormat#FL09_TURN_RATES} that its measured rate {@code |measuredDps|} is within
 *   {@link CardFormat#FL09_RATE_BAND} of (a read between rates, such as a reversal, is left out); a file without the
 *   measured rate falls back to the nominal {@code turnDps}. A read whose {@code |offDeg|} is over the header's
 *   {@link CardFormat#H_IN_VIEW_DEG} is left out (the tags may be out of the camera's view: not a missed detection).
 *   A nominal rate whose reads never reached its band is reported as not reached.</li>
 * </ul>
 */
public final class Fl09Analyzer extends CardAnalyzer {
    @Override
    public String card() {
        return "FL-09";
    }

    @Override
    public String section() {
        return FieldLabKeys.LIMELIGHT;
    }

    @Override
    public Map<String, Object> analyze(Context c) {
        Samples capture = new Samples();
        Samples targeting = new Samples();
        Samples staleness = new Samples();
        Samples total = new Samples();
        Samples gap = new Samples();
        Map<Integer, FpsCount> fps = new TreeMap<Integer, FpsCount>();
        Map<Integer, Turn> turns = new TreeMap<Integer, Turn>();
        long samples = 0;
        Set<Integer> nominalSeen = new java.util.TreeSet<Integer>();
        Set<Integer> reached = new java.util.TreeSet<Integer>();
        Set<String> outOfView = new LinkedHashSet<String>();
        Set<String> betweenRates = new LinkedHashSet<String>();
        for (CardRun run : c.runs) {
            CsvTable t = run.table;
            Set<String> readsA = new LinkedHashSet<String>();
            String iv = t.header(CardFormat.H_IN_VIEW_DEG);
            double inView = iv == null || iv.isEmpty() ? Double.NaN : Double.parseDouble(iv);
            for (int r = 0; r < t.rowCount(); r++) {
                String part = t.cell(r, "part");
                long readNs = t.longAt(r, "readNs");
                String frame = t.cell(r, "frameKey");
                String tagId = t.cell(r, "id");
                boolean valid = !t.cell(r, "valid").isEmpty() && truthy(t.cell(r, "valid")) && !tagId.isEmpty()
                        && !tagId.equals(Long.toString(CardFormat.FL09_NO_TAG));
                if (part.equals(CardFormat.FL09_PART_A)) {
                    if (!readsA.add(Long.toString(readNs))) {
                        continue; // one latency sample per read, not per tag
                    }
                    double cap = t.doubleAt(r, "captureMs");
                    double tar = t.doubleAt(r, "targetingMs");
                    double st = t.doubleAt(r, "stalenessMs");
                    if (Double.isNaN(cap) || Double.isNaN(tar) || Double.isNaN(st)) {
                        continue;
                    }
                    capture.add(cap);
                    targeting.add(tar);
                    staleness.add(st);
                    total.add(cap + tar + st);
                    String hub = t.cell(r, "hubStampNs");
                    if (!hub.isEmpty()) {
                        gap.add(Math.abs(Long.parseLong(hub) - readNs + st * 1e6) / 1e6);
                    }
                    samples++;
                } else if (part.startsWith(CardFormat.FL09_PART_C) && partCount(part) >= 0) {
                    if (!valid) {
                        continue;
                    }
                    int n = part.length() > 1 ? partCount(part) : (int) t.longAt(r, "nTags");
                    FpsCount f = fps.get(n);
                    if (f == null) {
                        f = new FpsCount();
                        fps.put(n, f);
                    }
                    if (f.frames.add(run.name + "/" + frame)) {
                        f.first = Math.min(f.first, readNs);
                        f.last = Math.max(f.last, readNs);
                        samples++;
                    }
                } else if (part.equals(CardFormat.FL09_PART_D)) {
                    int nominal = (int) Math.round(t.doubleAt(r, "turnDps"));
                    nominalSeen.add(nominal);
                    double off = t.hasColumn("offDeg") ? t.doubleAt(r, "offDeg") : Double.NaN;
                    if (!Double.isNaN(off) && !Double.isNaN(inView) && Math.abs(off) > inView) {
                        outOfView.add(run.name + "/" + readNs);
                        continue;
                    }
                    double measured = t.hasColumn("measuredDps") ? t.doubleAt(r, "measuredDps") : Double.NaN;
                    int rate = Double.isNaN(measured) ? nominal : rateBin(Math.abs(measured));
                    if (rate < 0) {
                        betweenRates.add(run.name + "/" + readNs);
                        continue;
                    }
                    reached.add(rate);
                    Turn tu = turns.get(rate);
                    if (tu == null) {
                        tu = new Turn();
                        turns.put(rate, tu);
                    }
                    String readKey = run.name + "/" + readNs;
                    if (tu.reads.add(readKey)) {
                        samples++;
                    }
                    if (valid) {
                        tu.detected.add(readKey);
                        String id = tagId;
                        List<Double> tx = tu.tx.get(id);
                        if (tx == null) {
                            tx = new ArrayList<Double>();
                            tu.tx.put(id, tx);
                            tu.lastFrame.put(id, null);
                        }
                        String key = run.name + "/" + frame;
                        if (!key.equals(tu.lastFrame.get(id))) {
                            tx.add(t.doubleAt(r, "txDeg"));
                            tu.lastFrame.put(id, key);
                        }
                    }
                } else {
                    c.warn("%s: part '%s' unknown (a, c, d; b waits for a light setup); ignored", run.name, part);
                }
            }
        }
        c.samples = samples;
        Map<String, Object> out = obj();
        if (capture.n > 0) {
            Map<String, Object> lat = obj();
            put(lat, Limelight.CAPTURE, dist(c, "latencyMs.capture", capture, FieldLabKeys.LOOP_BIN_MS,
                    FieldLabKeys.LOOP_BINS));
            put(lat, Limelight.TARGETING, dist(c, "latencyMs.targeting", targeting, FieldLabKeys.LOOP_BIN_MS,
                    FieldLabKeys.LOOP_BINS));
            put(lat, Limelight.STALENESS, dist(c, "latencyMs.staleness", staleness, FieldLabKeys.LOOP_BIN_MS,
                    FieldLabKeys.LOOP_BINS));
            put(lat, Limelight.TOTAL, dist(c, "latencyMs.total", total, FieldLabKeys.LOOP_BIN_MS,
                    FieldLabKeys.LOOP_BINS));
            out.put(Limelight.LATENCY_MS, lat);
        }
        put(out, Limelight.CAPTURE_FORM_GAP_MS, dist(c, Limelight.CAPTURE_FORM_GAP_MS, gap, FieldLabKeys.COST_BIN_MS,
                FieldLabKeys.COST_BINS));
        if (!fps.isEmpty()) {
            Map<String, Object> f = obj();
            for (Map.Entry<Integer, FpsCount> e : fps.entrySet()) {
                String key = "tags" + e.getKey();
                FpsCount fc = e.getValue();
                if (!key.equals(Limelight.TAGS1) && !key.equals(Limelight.TAGS2) && !key.equals(Limelight.TAGS4)) {
                    c.warn("fps with %d tags in view: not a card step (1, 2, 4); left out", e.getKey());
                    continue;
                }
                if (fc.frames.size() < 2 || fc.last <= fc.first) {
                    c.warn("fps with %d tags: too few frames", e.getKey());
                    continue;
                }
                double v = (fc.frames.size() - 1) / ((fc.last - fc.first) / 1e9);
                f.put(key, FieldLabJson.ratio(v));
                c.say("fps.%s: %s (%d frames)", key, fmt(v), fc.frames.size());
            }
            if (!f.isEmpty()) {
                out.put(Limelight.FPS, f);
            }
        }
        if (!outOfView.isEmpty() || !betweenRates.isEmpty()) {
            c.say("turn: %d reads outside the view and %d between rates left out", outOfView.size(),
                    betweenRates.size());
        }
        for (int nominal : nominalSeen) {
            if (!reached.contains(nominal)) {
                c.warn("turn %d deg/s: no read within %s%% of it (the rate was not reached; its frames are filed under"
                        + " the rate they reached, if any)", nominal, fmt(100 * CardFormat.FL09_RATE_BAND));
            }
        }
        if (!turns.isEmpty()) {
            Map<String, Object> tm = obj();
            for (Map.Entry<Integer, Turn> e : turns.entrySet()) {
                Turn tu = e.getValue();
                Map<String, Object> one = obj();
                double rate = (double) tu.detected.size() / tu.reads.size();
                one.put(Limelight.DETECT_RATE, FieldLabJson.ratio(rate));
                Samples d2 = new Samples();
                for (List<Double> tx : tu.tx.values()) {
                    for (int i = 1; i + 1 < tx.size(); i++) {
                        d2.add(tx.get(i) - 0.5 * (tx.get(i - 1) + tx.get(i + 1)));
                    }
                }
                String sigma = "n/a";
                if (d2.n >= 2) {
                    double s = Stats.std(d2.values, d2.n) / Math.sqrt(1.5);
                    one.put(Limelight.BEARING_SIGMA_DEG, FieldLabJson.ratio(s));
                    sigma = fmt(s);
                }
                tm.put(Integer.toString(e.getKey()), one);
                c.say("turn %d deg/s: detect rate %s, bearing sigma %s deg", e.getKey(), fmt(rate), sigma);
            }
            out.put(Limelight.TURN, tm);
        }
        return out;
    }

    /** The nominal rate a measured rate (deg/s, positive) is within the band of, or -1 between rates. */
    static int rateBin(double measuredDps) {
        for (double r : CardFormat.FL09_TURN_RATES) {
            if (Math.abs(measuredDps - r) <= CardFormat.FL09_RATE_BAND * r) {
                return (int) Math.round(r);
            }
        }
        return -1;
    }

    /** The tag count of a part-c label ({@code c4} is 4), 0 for a plain {@code c}, -1 when not a part-c label. */
    static int partCount(String part) {
        if (part.equals(CardFormat.FL09_PART_C)) {
            return 0;
        }
        try {
            return Integer.parseInt(part.substring(CardFormat.FL09_PART_C.length()));
        } catch (NumberFormatException e) {
            return -1;
        }
    }

    private static final class FpsCount {
        final Set<String> frames = new LinkedHashSet<String>();
        long first = Long.MAX_VALUE;
        long last = Long.MIN_VALUE;
    }

    private static final class Turn {
        final Set<String> reads = new LinkedHashSet<String>();
        final Set<String> detected = new LinkedHashSet<String>();
        final Map<String, List<Double>> tx = new LinkedHashMap<String, List<Double>>();
        final Map<String, String> lastFrame = new LinkedHashMap<String, String>();
    }
}
