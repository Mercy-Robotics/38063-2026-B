package org.firstinspires.ftc.teamcode.shotfit;

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.shot.ShotParams;

/** Session folders and reports, in the data/shotfit/README.md format. */
public final class ShotFitIo {
    private ShotFitIo() {
    }

    /** Reads a session folder: session.csv, shots.csv, points/<shot_id>.csv. */
    public static ShotFit.Session read(File dir) throws IOException {
        ShotFit.Session s = new ShotFit.Session();
        for (String[] row : csv(new File(dir, "session.csv"))) {
            if (row.length >= 2) {
                s.info.put(row[0].trim(), row[1].trim());
            }
        }
        List<String[]> rows = csv(new File(dir, "shots.csv"));
        String[] head = rows.get(0);
        for (int i = 1; i < rows.size(); i++) {
            String[] r = rows.get(i);
            ShotFit.Shot sh = new ShotFit.Shot();
            sh.id = col(head, r, "shot_id");
            sh.ballId = col(head, r, "ball_id");
            sh.piece = "NECTAR".equalsIgnoreCase(col(head, r, "piece")) ? ShotParams.NECTAR : ShotParams.POLLEN;
            sh.massKg = num(col(head, r, "mass_g"), Double.NaN) / 1000.0;
            sh.diameterM = num(col(head, r, "diameter_mm"), Double.NaN) / 1000.0;
            sh.part = (int) num(col(head, r, "part"), 2);
            double rpm = num(col(head, r, "wheel_feed_rpm"), Double.NaN);
            sh.wheelRadPerS = rpm * 2.0 * Math.PI / 60.0;
            sh.hoodRad = Math.toRadians(num(col(head, r, "hood_meas_deg"), Double.NaN));
            sh.liftM = num(col(head, r, "lift_mm"), Double.NaN) / 1000.0;
            sh.feedMps = num(col(head, r, "feed_mps"), Double.NaN);
            sh.spinRadPerS = num(col(head, r, "spin_rad_s"), Double.NaN);
            sh.offLineMm = num(col(head, r, "off_line_mm"), 0.0);
            sh.use = !"no".equalsIgnoreCase(col(head, r, "use"));
            sh.notes = col(head, r, "notes");
            if (Double.isNaN(sh.massKg) || Double.isNaN(sh.diameterM)) {
                throw new IOException("shots.csv: " + sh.id + " needs mass_g and diameter_mm");
            }
            File pf = new File(new File(dir, "points"), sh.id + ".csv");
            List<String[]> pts = csv(pf);
            String[] ph = pts.get(0);
            int n = pts.size() - 1;
            sh.t = new double[n];
            sh.x = new double[n];
            sh.z = new double[n];
            sh.flag = new String[n];
            sh.frame = new int[n];
            for (int j = 0; j < n; j++) {
                String[] q = pts.get(j + 1);
                sh.frame[j] = (int) num(col(ph, q, "frame"), j);
                sh.t[j] = num(col(ph, q, "t_s"), Double.NaN);
                sh.x[j] = num(col(ph, q, "x_m"), Double.NaN);
                sh.z[j] = num(col(ph, q, "z_m"), Double.NaN);
                String fl = col(ph, q, "flag");
                sh.flag[j] = fl.isEmpty() ? "ok" : fl;
                if (Double.isNaN(sh.t[j]) || Double.isNaN(sh.x[j]) || Double.isNaN(sh.z[j])) {
                    sh.flag[j] = "blur";
                }
            }
            s.shots.add(sh);
        }
        return s;
    }

    /** The inverse of {@link #read}. */
    public static void write(ShotFit.Session s, File dir) throws IOException {
        File pts = new File(dir, "points");
        if (!pts.isDirectory() && !pts.mkdirs()) {
            throw new IOException("cannot create " + pts);
        }
        StringBuilder sb = new StringBuilder("key,value\n");
        for (Map.Entry<String, String> e : s.info.entrySet()) {
            sb.append(e.getKey()).append(',').append(e.getValue()).append('\n');
        }
        text(new File(dir, "session.csv"), sb.toString());
        sb = new StringBuilder("shot_id,ball_id,piece,mass_g,diameter_mm,part,wheel_feed_rpm,hood_meas_deg,lift_mm,"
                + "feed_mps,spin_rad_s,off_line_mm,use,notes\n");
        for (ShotFit.Shot sh : s.shots) {
            sb.append(String.format(Locale.ROOT, "%s,%s,%s,%.2f,%.2f,%d,%s,%s,%s,%s,%s,%.0f,%s,%s%n", sh.id, sh.ballId,
                    ShotFit.pieceName(sh.piece), sh.massKg * 1000, sh.diameterM * 1000,
                    sh.part, opt(sh.wheelRadPerS * 60 / (2 * Math.PI), "%.1f"), opt(Math.toDegrees(sh.hoodRad), "%.2f"),
                    opt(sh.liftM * 1000, "%.0f"), opt(sh.feedMps, "%.2f"), opt(sh.spinRadPerS, "%.1f"), sh.offLineMm,
                    sh.use ? "yes" : "no", sh.notes));
            StringBuilder pb = new StringBuilder("shot_id,frame,t_s,x_m,z_m,stripe_deg,flag\n");
            for (int j = 0; j < sh.t.length; j++) {
                pb.append(String.format(Locale.ROOT, "%s,%d,%.6f,%.4f,%.4f,,%s%n", sh.id, sh.frame[j], sh.t[j], sh.x[j],
                        sh.z[j], sh.flag[j]));
            }
            text(new File(pts, sh.id + ".csv"), pb.toString());
        }
        text(new File(dir, "shots.csv"), sb.toString());
    }

    private static String opt(double v, String f) {
        return Double.isFinite(v) ? String.format(Locale.ROOT, f, v) : "";
    }

    private static void text(File f, String s) throws IOException {
        try (Writer w = new OutputStreamWriter(Files.newOutputStream(f.toPath()), StandardCharsets.UTF_8)) {
            w.write(s);
        }
    }

    private static List<String[]> csv(File f) throws IOException {
        List<String[]> out = new ArrayList<>();
        try (BufferedReader br = Files.newBufferedReader(f.toPath(), StandardCharsets.UTF_8)) {
            String line;
            while ((line = br.readLine()) != null) {
                if (line.trim().isEmpty() || line.startsWith("#")) {
                    continue;
                }
                out.add(line.split(",", -1));
            }
        }
        if (out.isEmpty()) {
            throw new IOException(f + " is empty");
        }
        return out;
    }

    private static String col(String[] head, String[] row, String name) {
        for (int i = 0; i < head.length; i++) {
            if (head[i].trim().equals(name)) {
                return i < row.length ? row[i].trim() : "";
            }
        }
        return "";
    }

    static double num(String s, double dflt) {
        if (s == null || s.trim().isEmpty()) {
            return dflt;
        }
        try {
            return Double.parseDouble(s.trim());
        } catch (NumberFormatException e) {
            return dflt;
        }
    }

    public static File writeReport(ShotFit.Result r, File dir) throws IOException {
        File f = new File(dir, "fit-report.txt");
        text(f, r.report());
        return f;
    }
}
