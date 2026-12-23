package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.localization.PoseState;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

/**
 * Localization truth scoring: ATE, heading error, NEES, NIS, the confusion matrix, and the turned-in-place
 * detector. Truth never reaches robot code. The fused pose is read by name through {@link Probe}.
 */
public final class LocTruth {
    /** The 6.14 detector: true yaw rate over this (rad/s) ... */
    public static final double SPIN_RATE_RADPS = StrictMath.toRadians(90.0);
    /** ... for over this long (s) ... */
    public static final double SPIN_MIN_S = 1.0;
    /** ... while the true translation is under this (m/s) ... */
    public static final double SPIN_MAX_SPEED_MPS = 0.1;
    /** ... and the plan asks for under this (rad/s). */
    public static final double SPIN_PLAN_MAX_RADPS = StrictMath.toRadians(15.0);
    /** An accepted update is "bad" when the error after it is over this many sigma. */
    public static final double BAD_SIGMA = 3.0;

    /** The seed set this run asked for ({@code -Pqb.simSet=nightly}; anything else is the PR set). */
    public static boolean nightly() {
        return "nightly".equals(System.getProperty("qb.simSet", "pr"));
    }

    // ---- the fused pose

    /** One loop's localizer output, read from {@code RobotState.loc}. */
    public static final class Probe {
        public double xM;
        public double yM;
        public double headingRad;
        public boolean hasCovariance;
        /** Row-major x, y, heading covariance. */
        public final double[] p = new double[9];
        public double fixAgeS = Double.POSITIVE_INFINITY;
        public final double[] wallFixAgeS = new double[4];
        public double anchorAgeS = Double.POSITIVE_INFINITY;
        public String trust = "";
        public String lastReject = "NONE";
        public String lastRejectKind = "NONE";
        public boolean driveHold;
        public String holdReason = "NONE";
        public boolean relocalized;
        /** NaN when the localizer made no update this loop. */
        public double nisD2 = Double.NaN;
        public int nisDof;
        public String nisSource = "";
        public boolean rangeUpdate;
        public boolean fold;

        /** Reads {@code s}. */
        public Probe read(RobotState s) {
            PoseState loc = s.loc;
            xM = loc.xM;
            yM = loc.yM;
            headingRad = loc.headingRad;
            loc.covariance(p);
            hasCovariance = loc.pXX > 0.0 && loc.pYY > 0.0 && loc.pHH > 0.0;
            fixAgeS = loc.fixAgeS;
            System.arraycopy(loc.wallFixAgeS, 0, wallFixAgeS, 0, 4);
            anchorAgeS = loc.anchorAgeS;
            trust = String.valueOf(loc.trust);
            lastReject = String.valueOf(loc.lastReject);
            lastRejectKind = String.valueOf(loc.lastReject.kind);
            driveHold = loc.driveHold;
            holdReason = String.valueOf(loc.holdReason);
            relocalized = loc.relocalizedThisLoop;
            nisD2 = loc.lastUpdateD2;
            nisDof = loc.lastUpdateDof;
            nisSource = loc.lastUpdateKind;
            rangeUpdate = loc.rangeUpdatedThisLoop;
            fold = loc.foldedThisLoop;
            return this;
        }

        /** 1-sigma position radius (larger xy eigenvalue), m; NaN without covariance. */
        public double positionSigmaM() {
            if (!hasCovariance) {
                return Double.NaN;
            }
            double a = p[0];
            double b = p[1];
            double d = p[4];
            double tr = 0.5 * (a + d);
            double disc = StrictMath.sqrt(0.25 * (a - d) * (a - d) + b * b);
            return StrictMath.sqrt(tr + disc);
        }
    }

    // ---- scores

    /** A growable sample list with percentiles. */
    public static final class Samples {
        private double[] v = new double[256];
        private int n;
        private double sum;
        private double sumSq;

        public void add(double x) {
            if (Double.isNaN(x)) {
                return;
            }
            if (n == v.length) {
                v = Arrays.copyOf(v, n * 2);
            }
            v[n++] = x;
            sum += x;
            sumSq += x * x;
        }

        public int count() {
            return n;
        }

        /** Sample {@code i} in the order added. */
        public double at(int i) {
            return v[i];
        }

        public double mean() {
            return n == 0 ? Double.NaN : sum / n;
        }

        public double rms() {
            return n == 0 ? Double.NaN : StrictMath.sqrt(sumSq / n);
        }

        public double max() {
            double m = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < n; i++) {
                m = Math.max(m, v[i]);
            }
            return n == 0 ? Double.NaN : m;
        }

        /** The {@code q} quantile (0 to 1), nearest rank; NaN when empty. */
        public double quantile(double q) {
            if (n == 0) {
                return Double.NaN;
            }
            double[] s = Arrays.copyOf(v, n);
            Arrays.sort(s);
            int k = (int) StrictMath.ceil(q * n) - 1;
            return s[Math.max(0, Math.min(n - 1, k))];
        }
    }

    /** Counts for one reject reason (or ACCEPTED per source). */
    public static final class Cell {
        public long acceptedGood;
        public long acceptedBad;
        public long rejectedGood;
        public long rejectedBad;

        public long total() {
            return acceptedGood + acceptedBad + rejectedGood + rejectedBad;
        }
    }

    /** Position error (m), every loop. */
    public final Samples posErr = new Samples();
    /** Position error (m) on loops whose {@code fixAgeS} is 0.5 s or less. */
    public final Samples posErrFresh = new Samples();
    /** Absolute heading error (rad), every loop. */
    public final Samples headErr = new Samples();
    /** NEES (3 dof) on loops with a covariance. */
    public final Samples nees = new Samples();
    /** NIS per source (each normalized by its dof, so the band is about 1). */
    public final Map<String, Samples> nis = new TreeMap<>();
    /** The confusion matrix: per source, per reason ("ACCEPTED" for accepted updates). */
    public final Map<String, Map<String, Cell>> confusion = new TreeMap<>();

    private double spinRunS;
    /** The longest run (s) that met every turned-in-place condition. */
    public double longestSpinS;
    /** True once a run lasted over {@link #SPIN_MIN_S}. */
    public boolean turnedInPlace;
    /** Sim time (s) the first turn in place was seen; NaN if none. */
    public double turnedInPlaceAtS = Double.NaN;

    private final double[] e3 = new double[3];
    private final double[] inv = new double[9];

    /** Scores one loop against the truth pose (field frame, m and rad). */
    public void sample(double truthX, double truthY, double truthH, Probe est) {
        double ex = est.xM - truthX;
        double ey = est.yM - truthY;
        double eh = PinpointPlant.wrap(est.headingRad - truthH);
        double ep = StrictMath.sqrt(ex * ex + ey * ey);
        posErr.add(ep);
        headErr.add(Math.abs(eh));
        if (est.fixAgeS <= 0.5) {
            posErrFresh.add(ep);
        }
        if (est.hasCovariance) {
            e3[0] = ex;
            e3[1] = ey;
            e3[2] = eh;
            if (invert3(est.p, inv)) {
                double q = 0.0;
                for (int i = 0; i < 3; i++) {
                    for (int j = 0; j < 3; j++) {
                        q += e3[i] * inv[3 * i + j] * e3[j];
                    }
                }
                nees.add(q);
            }
        }
        if (!Double.isNaN(est.nisD2) && est.nisDof > 0) {
            nis(est.nisSource, est.nisD2, est.nisDof);
        }
    }

    /** One innovation: {@code d2} with {@code dof} degrees of freedom from {@code source}. */
    public void nis(String source, double d2, int dof) {
        nis.computeIfAbsent(source, k -> new Samples()).add(d2 / dof);
    }

    /**
     * One measurement decision ({@code reason}: "ACCEPTED" or a {@code RejectReason}) and whether truth says it was
     * good.
     */
    public void decision(String source, String reason, boolean truthGood) {
        Cell c = confusion.computeIfAbsent(source, k -> new TreeMap<>()).computeIfAbsent(reason, k -> new Cell());
        boolean accepted = "ACCEPTED".equals(reason);
        if (accepted && truthGood) {
            c.acceptedGood++;
        } else if (accepted) {
            c.acceptedBad++;
        } else if (truthGood) {
            c.rejectedGood++;
        } else {
            c.rejectedBad++;
        }
    }

    /** Accepted updates from {@code source} the truth calls bad, as a fraction of all accepted (0 when none). */
    public double acceptedBadFraction(String source) {
        Map<String, Cell> m = confusion.get(source);
        Cell c = m == null ? null : m.get("ACCEPTED");
        if (c == null || c.acceptedGood + c.acceptedBad == 0) {
            return 0.0;
        }
        return (double) c.acceptedBad / (c.acceptedGood + c.acceptedBad);
    }

    /** Accepted updates from {@code source} the truth calls bad (a count). */
    public long acceptedBad(String source) {
        Map<String, Cell> m = confusion.get(source);
        Cell c = m == null ? null : m.get("ACCEPTED");
        return c == null ? 0L : c.acceptedBad;
    }

    /**
     * Turned-in-place detector, fed every loop: true yaw rate over 90 deg/s for over 1 s while barely translating
     * and the plan asks under 15 deg/s.
     */
    public void spin(double nowS, double dtS, double trueOmega, double trueSpeed, double planOmega) {
        boolean on = Math.abs(trueOmega) > SPIN_RATE_RADPS && trueSpeed < SPIN_MAX_SPEED_MPS
                && Math.abs(planOmega) < SPIN_PLAN_MAX_RADPS;
        spinRunS = on ? spinRunS + dtS : 0.0;
        longestSpinS = Math.max(longestSpinS, spinRunS);
        if (spinRunS > SPIN_MIN_S && !turnedInPlace) {
            turnedInPlace = true;
            turnedInPlaceAtS = nowS;
        }
    }

    /** Adds every sample and count of {@code o} (to score a seed set as one). */
    public void merge(LocTruth o) {
        copy(o.posErr, posErr);
        copy(o.posErrFresh, posErrFresh);
        copy(o.headErr, headErr);
        copy(o.nees, nees);
        for (Map.Entry<String, Samples> e : o.nis.entrySet()) {
            copy(e.getValue(), nis.computeIfAbsent(e.getKey(), k -> new Samples()));
        }
        for (Map.Entry<String, Map<String, Cell>> s : o.confusion.entrySet()) {
            for (Map.Entry<String, Cell> r : s.getValue().entrySet()) {
                Cell c = confusion.computeIfAbsent(s.getKey(), k -> new TreeMap<>())
                        .computeIfAbsent(r.getKey(), k -> new Cell());
                c.acceptedGood += r.getValue().acceptedGood;
                c.acceptedBad += r.getValue().acceptedBad;
                c.rejectedGood += r.getValue().rejectedGood;
                c.rejectedBad += r.getValue().rejectedBad;
            }
        }
        longestSpinS = Math.max(longestSpinS, o.longestSpinS);
        turnedInPlace |= o.turnedInPlace;
    }

    private static void copy(Samples from, Samples to) {
        for (int i = 0; i < from.n; i++) {
            to.add(from.v[i]);
        }
    }

    /** The markdown report ({@code build/reports/loc-truth.md}). */
    public String report(String title) {
        StringBuilder b = new StringBuilder();
        b.append("# ").append(title).append("\n\n");
        b.append("Truth scoring (LOCALIZATION.md 18.2 item 5; TEST-PLAN.md 6.13). Generated by the sim; [est] bands.\n\n");
        b.append("| Measure | Value | Band |\n|---|---|---|\n");
        row(b, "ATE RMS (mm)", posErr.rms() * 1000.0, "");
        row(b, "Position error p95 (mm)", posErr.quantile(0.95) * 1000.0, "80 or less");
        row(b, "Position error p95, fix 0.5 s or fresher (mm)", posErrFresh.quantile(0.95) * 1000.0, "30 or less");
        row(b, "Heading error p95 (deg)", StrictMath.toDegrees(headErr.quantile(0.95)), "1.0 or less");
        row(b, "NEES mean (3 dof)", nees.mean(), "2 to 4");
        for (Map.Entry<String, Samples> e : nis.entrySet()) {
            row(b, "NIS mean per dof, " + e.getKey(), e.getValue().mean(), "0.5 to 2");
        }
        row(b, "Longest turn in place (s)", longestSpinS, "1.0 or less");
        b.append("\n## Confusion matrix\n\n");
        b.append("| Source | Reason | Accepted, good | Accepted, bad | Rejected, good | Rejected, bad |\n");
        b.append("|---|---|---|---|---|---|\n");
        for (Map.Entry<String, Map<String, Cell>> s : confusion.entrySet()) {
            for (Map.Entry<String, Cell> r : s.getValue().entrySet()) {
                Cell c = r.getValue();
                b.append("| ").append(s.getKey()).append(" | ").append(r.getKey()).append(" | ").append(c.acceptedGood)
                        .append(" | ").append(c.acceptedBad).append(" | ").append(c.rejectedGood).append(" | ")
                        .append(c.rejectedBad).append(" |\n");
            }
        }
        return b.toString();
    }

    private static void row(StringBuilder b, String name, double v, String band) {
        b.append("| ").append(name).append(" | ")
                .append(Double.isNaN(v) ? "n/a" : String.valueOf(Math.round(v * 1000.0) / 1000.0)).append(" | ")
                .append(band).append(" |\n");
    }

    /** Writes {@link #report} to {@code TeamCode/build/reports/loc-truth.md}; returns the file. */
    public File writeReport(String title) {
        File dir = new File(SimFiles.projectRoot(), "TeamCode/build/reports");
        File f = new File(dir, "loc-truth.md");
        try {
            Files.createDirectories(dir.toPath());
            Files.write(f.toPath(), report(title).getBytes(StandardCharsets.UTF_8));
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        return f;
    }

    /** Inverts a symmetric 3x3; false when singular. */
    static boolean invert3(double[] m, double[] out) {
        double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
        double A = e * i - f * h;
        double B = -(d * i - f * g);
        double C = d * h - e * g;
        double det = a * A + b * B + c * C;
        if (!(Math.abs(det) > 1e-300)) {
            return false;
        }
        out[0] = A / det;
        out[1] = -(b * i - c * h) / det;
        out[2] = (b * f - c * e) / det;
        out[3] = B / det;
        out[4] = (a * i - c * g) / det;
        out[5] = -(a * f - c * d) / det;
        out[6] = C / det;
        out[7] = -(a * h - b * g) / det;
        out[8] = (a * e - b * d) / det;
        return true;
    }
}
