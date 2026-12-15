package org.firstinspires.ftc.teamcode.sim.shot;

import java.io.File;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Monte Carlo tables over shot records (SHOT-PHYSICS.md 16.1): the reliability table (make rate, fired share, refusal
 * share per piece and range bin), the P(make) calibration table (0.1 bins, TEST-PLAN.md 6.10 V2), and a make map
 * (range by bearing cells) written as CSV and Markdown under {@code TeamCode/build/reports/shot-sim/}. No WPILOG (the
 * sim has no log writer for shot records yet; docs/m4/handoffs-m4-sim.md).
 */
public final class ShotMonteCarlo {
    public static final String REPORT_DIR = "build/reports/shot-sim";

    /** One kept shot (a copy of the rig's reused record). */
    public static final class Row {
        public int piece;
        public double rangeM;
        public double bearingRad;
        public double speedMps;
        public double omegaRadPerS;
        public boolean fired;
        public boolean made;
        public String outcome;
        public double pMake;
        public String reason;
        public double latM;
        public double vertM;
        public double exitMps;
        public int loopsToFire;
        public double descentDeg;
        public double arriveMps;
        public String shapes;

        static Row of(ShotRig.ShotRecord r) {
            Row w = new Row();
            w.piece = r.piece;
            w.rangeM = r.rangeM;
            w.bearingRad = r.bearingRad;
            w.speedMps = r.speedMps;
            w.omegaRadPerS = r.omegaRadPerS;
            w.fired = r.fired;
            w.made = r.made;
            w.outcome = r.outcome == null ? "REFUSED" : r.outcome.name();
            w.pMake = r.pMake;
            w.reason = r.reasonName == null ? "" : r.reasonName;
            w.latM = r.latM;
            w.vertM = r.vertM;
            w.exitMps = r.exitMps;
            w.loopsToFire = r.loopsToFire;
            w.descentDeg = StrictMath.toDegrees(r.descentRad);
            w.arriveMps = r.arriveMps;
            w.shapes = (r.firstShape == null ? "-" : r.firstShape) + ">" + (r.lastShape == null ? "-" : r.lastShape)
                    + "/" + r.contacts;
            return w;
        }
    }

    public final String name;
    public final List<Row> rows = new ArrayList<>();

    public ShotMonteCarlo(String name) {
        this.name = name;
    }

    public void add(ShotRig.ShotRecord r) {
        rows.add(Row.of(r));
    }

    public int count() {
        return rows.size();
    }

    public int fired() {
        int n = 0;
        for (Row r : rows) {
            if (r.fired) {
                n++;
            }
        }
        return n;
    }

    public int made() {
        int n = 0;
        for (Row r : rows) {
            if (r.made) {
                n++;
            }
        }
        return n;
    }

    /** Makes over fired shots (refusals are not misses; TEST-PLAN.md 6.10). NaN when nothing fired. */
    public double makeRateOfFired() {
        int f = fired();
        return f == 0 ? Double.NaN : made() / (double) f;
    }

    /** Makes over all attempts (a refusal counts as no make). */
    public double makeRateOfAll() {
        return rows.isEmpty() ? Double.NaN : made() / (double) rows.size();
    }

    /** The share of attempts the policy fired. */
    public double firedShare() {
        return rows.isEmpty() ? Double.NaN : fired() / (double) rows.size();
    }

    /** A subset by piece (-1 any) and range [lo, hi). */
    public ShotMonteCarlo subset(int piece, double rangeLo, double rangeHi) {
        ShotMonteCarlo s = new ShotMonteCarlo(name);
        for (Row r : rows) {
            if ((piece < 0 || r.piece == piece) && r.rangeM >= rangeLo && r.rangeM < rangeHi) {
                s.rows.add(r);
            }
        }
        return s;
    }

    /** P(make) calibration over fired shots: per 0.1 bin, {count, mean predicted, observed}. */
    public double[][] calibration() {
        double[][] t = new double[10][3];
        for (Row r : rows) {
            if (!r.fired || Double.isNaN(r.pMake)) {
                continue;
            }
            int b = (int) Math.floor(r.pMake * 10.0);
            b = Math.max(0, Math.min(9, b));
            t[b][0]++;
            t[b][1] += r.pMake;
            t[b][2] += r.made ? 1 : 0;
        }
        for (double[] b : t) {
            if (b[0] > 0) {
                b[1] /= b[0];
                b[2] /= b[0];
            }
        }
        return t;
    }

    /** The reliability table as Markdown: per piece and range bin (bin width in m). */
    public String reliabilityMarkdown(double binM) {
        StringBuilder sb = new StringBuilder();
        sb.append("| piece | range (m) | attempts | fired | made | make of fired | make of all |\n");
        sb.append("|---|---|---|---|---|---|---|\n");
        for (int p = 0; p < 2; p++) {
            for (double lo = 0.75; lo < 4.0; lo += binM) {
                ShotMonteCarlo s = subset(p, lo, lo + binM);
                if (s.count() == 0) {
                    continue;
                }
                sb.append(String.format(Locale.ROOT, "| %s | %.2f-%.2f | %d | %d | %d | %.3f | %.3f |%n",
                        p == ShotTruthWorld.POLLEN ? "POLLEN" : "NECTAR", lo, lo + binM, s.count(), s.fired(),
                        s.made(), s.makeRateOfFired(), s.makeRateOfAll()));
            }
        }
        return sb.toString();
    }

    /** The calibration table as Markdown. */
    public String calibrationMarkdown() {
        StringBuilder sb = new StringBuilder();
        sb.append("| P(make) bin | shots | mean predicted | observed |\n|---|---|---|---|\n");
        double[][] t = calibration();
        for (int b = 0; b < 10; b++) {
            if (t[b][0] == 0) {
                continue;
            }
            sb.append(String.format(Locale.ROOT, "| %.1f-%.1f | %d | %.3f | %.3f |%n", b / 10.0, (b + 1) / 10.0,
                    (int) t[b][0], t[b][1], t[b][2]));
        }
        return sb.toString();
    }

    /** Refusal and outcome counts. */
    public String outcomesMarkdown() {
        java.util.TreeMap<String, Integer> m = new java.util.TreeMap<>();
        for (Row r : rows) {
            String k = r.fired ? r.outcome : "REFUSED " + r.reason;
            m.merge(k, 1, Integer::sum);
        }
        StringBuilder sb = new StringBuilder("| outcome | count |\n|---|---|\n");
        for (java.util.Map.Entry<String, Integer> e : m.entrySet()) {
            sb.append("| ").append(e.getKey()).append(" | ").append(e.getValue()).append(" |\n");
        }
        return sb.toString();
    }

    /** Writes {@code <name>.csv} (every row) and {@code <name>.md} (the tables) to the report folder. */
    public File write(String header) throws IOException {
        File dir = new File(REPORT_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create " + dir);
        }
        File csv = new File(dir, name + ".csv");
        try (Writer w = new OutputStreamWriter(Files.newOutputStream(csv.toPath()), StandardCharsets.UTF_8)) {
            w.write("piece,range_m,bearing_deg,speed_mps,omega_deg_s,fired,made,outcome,p_make,reason,lat_mm,vert_mm,"
                    + "exit_mps,loops_to_fire,descent_deg,arrive_mps,contacts\n");
            for (Row r : rows) {
                w.write(String.format(Locale.ROOT, "%s,%.3f,%.2f,%.3f,%.2f,%b,%b,%s,%.4f,%s,%.1f,%.1f,%.3f,%d,%.1f,%.2f,%s%n",
                        r.piece == ShotTruthWorld.POLLEN ? "POLLEN" : "NECTAR", r.rangeM,
                        StrictMath.toDegrees(r.bearingRad), r.speedMps, StrictMath.toDegrees(r.omegaRadPerS), r.fired,
                        r.made, r.outcome, r.pMake, r.reason, r.latM * 1000.0, r.vertM * 1000.0, r.exitMps,
                        r.loopsToFire, r.descentDeg, r.arriveMps, r.shapes));
            }
        }
        File md = new File(dir, name + ".md");
        try (Writer w = new OutputStreamWriter(Files.newOutputStream(md.toPath()), StandardCharsets.UTF_8)) {
            w.write("# Shot sim: " + name + "\n\n" + header + "\n\n");
            w.write(String.format(Locale.ROOT, "Attempts %d, fired %d, made %d, make of fired %.3f.%n%n", count(),
                    fired(), made(), makeRateOfFired()));
            w.write("## Reliability\n\n" + reliabilityMarkdown(0.5) + "\n");
            w.write("## Outcomes\n\n" + outcomesMarkdown() + "\n");
            w.write("## P(make) calibration\n\n" + calibrationMarkdown() + "\n");
            w.write("## Make map (make of fired; rows range, columns bearing)\n\n" + makeMapMarkdown() + "\n");
        }
        return md;
    }

    /** Make map: range rows by bearing columns (the distinct values in the rows). */
    public String makeMapMarkdown() {
        java.util.TreeSet<Double> ranges = new java.util.TreeSet<>();
        java.util.TreeSet<Double> bearings = new java.util.TreeSet<>();
        for (Row r : rows) {
            ranges.add(round3(r.rangeM));
            bearings.add(round3(StrictMath.toDegrees(r.bearingRad)));
        }
        StringBuilder sb = new StringBuilder("| range (m) |");
        for (double b : bearings) {
            sb.append(String.format(Locale.ROOT, " %.0f deg |", b));
        }
        sb.append("\n|---|");
        for (int i = 0; i < bearings.size(); i++) {
            sb.append("---|");
        }
        sb.append('\n');
        for (double rg : ranges) {
            sb.append(String.format(Locale.ROOT, "| %.2f |", rg));
            for (double b : bearings) {
                int f = 0;
                int mk = 0;
                for (Row r : rows) {
                    if (round3(r.rangeM) == rg && round3(StrictMath.toDegrees(r.bearingRad)) == b && r.fired) {
                        f++;
                        mk += r.made ? 1 : 0;
                    }
                }
                sb.append(f == 0 ? " - |" : String.format(Locale.ROOT, " %.2f |", mk / (double) f));
            }
            sb.append('\n');
        }
        return sb.toString();
    }

    private static double round3(double v) {
        return Math.round(v * 1000.0) / 1000.0;
    }
}
