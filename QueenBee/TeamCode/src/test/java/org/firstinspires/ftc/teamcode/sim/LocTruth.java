package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.RobotState;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.lang.reflect.Field;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

/**
 * Truth scoring for localization (LOCALIZATION.md 18.2 item 5; TEST-PLAN.md 6.13 "Fusion" and 6.14; M3-PLAN.md 6):
 * ATE over a run (RMS and p95 of the position error against the sim truth), the heading error, the position error
 * while a fix is fresh, NEES (the 3-dof error against the fused covariance, averaging near 3), NIS per source, the
 * per-reason confusion matrix (rejected but good, accepted but bad) written to {@code build/reports/loc-truth.md}, and
 * the "turned in place" detector of 6.14 (true yaw rate over 90 deg/s for over 1 s while the true translation is under
 * 0.1 m/s and the plan asks for under 15 deg/s). Test tree only: truth never reaches robot code.
 * <p>
 * The fused pose is read through {@link Probe}, which finds {@code RobotState.loc} (a {@code PoseState}, M3 phase B) by
 * name, so this package builds before the localizer is wired; until then it reads the M1 mirror fields
 * ({@code RobotState.xM}, {@code yM}, {@code headingRad}) and reports no covariance. The per-loop signals the scoring
 * needs and {@code PoseState} does not carry yet are named in {@link Probe} and listed in docs/m3/handoffs-m3-sim.md.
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
    /** An accepted update is "bad" when the error after it is over this many sigma (TEST-PLAN.md 6.13). */
    public static final double BAD_SIGMA = 3.0;

    /** True once CORE phase B wired the localizer ({@code LocSimGate.WIRED}, read by name; false when absent). */
    public static boolean wired() {
        try {
            Class<?> c = Class.forName("org.firstinspires.ftc.teamcode.sim.LocSimGate");
            return c.getField("WIRED").getBoolean(null);
        } catch (ReflectiveOperationException e) {
            return false;
        }
    }

    /** The seed set this run asked for ({@code -Pqb.simSet=nightly}; anything else is the PR set; G17). */
    public static boolean nightly() {
        return "nightly".equals(System.getProperty("qb.simSet", "pr"));
    }

    // ---------------------------------------------------------------- the fused pose, read by name

    /**
     * One loop's localizer output. Field names it looks for on {@code RobotState.loc}: the {@code PoseState} fields
     * ({@code xM}, {@code yM}, {@code headingRad}, {@code pXX} to {@code pHH}, {@code fixAgeS}, {@code wallFixAgeS},
     * {@code anchorAgeS}, {@code trust}, {@code lastReject}, {@code driveHold}, {@code holdReason},
     * {@code relocalizedThisLoop}) plus the scoring signals {@link #NIS_D2}, {@link #NIS_DOF}, {@link #NIS_SOURCE},
     * {@link #RANGE_UPDATE}, and {@link #FOLD} (handoffs).
     */
    public static final class Probe {
        public static final String NIS_D2 = "lastUpdateD2";
        public static final String NIS_DOF = "lastUpdateDof";
        public static final String NIS_SOURCE = "lastUpdateKind";
        public static final String RANGE_UPDATE = "rangeUpdatedThisLoop";
        public static final String FOLD = "foldedThisLoop";

        public boolean wired;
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
        /** NaN when the localizer made no update this loop or does not publish it. */
        public double nisD2 = Double.NaN;
        public int nisDof;
        public String nisSource = "";
        public boolean hasNis;
        public boolean rangeUpdate;
        public boolean fold;
        public boolean hasModeSignals;

        /** Reads {@code s}. */
        public Probe read(RobotState s) {
            Object loc = get(s, "loc");
            wired = loc != null;
            if (loc == null) {
                xM = s.xM;
                yM = s.yM;
                headingRad = s.headingRad;
                hasCovariance = false;
                return this;
            }
            xM = dbl(loc, "xM");
            yM = dbl(loc, "yM");
            headingRad = dbl(loc, "headingRad");
            double xx = dbl(loc, "pXX");
            double xy = dbl(loc, "pXY");
            double xh = dbl(loc, "pXH");
            double yy = dbl(loc, "pYY");
            double yh = dbl(loc, "pYH");
            double hh = dbl(loc, "pHH");
            p[0] = xx; p[1] = xy; p[2] = xh;
            p[3] = xy; p[4] = yy; p[5] = yh;
            p[6] = xh; p[7] = yh; p[8] = hh;
            hasCovariance = xx > 0.0 && yy > 0.0 && hh > 0.0;
            fixAgeS = dbl(loc, "fixAgeS");
            Object w = get(loc, "wallFixAgeS");
            if (w instanceof double[]) {
                System.arraycopy((double[]) w, 0, wallFixAgeS, 0, 4);
            }
            anchorAgeS = dbl(loc, "anchorAgeS");
            trust = String.valueOf(get(loc, "trust"));
            Object rej = get(loc, "lastReject");
            lastReject = String.valueOf(rej);
            lastRejectKind = String.valueOf(get(rej, "kind"));
            driveHold = bool(loc, "driveHold");
            holdReason = String.valueOf(get(loc, "holdReason"));
            relocalized = bool(loc, "relocalizedThisLoop");
            Object d2 = get(loc, NIS_D2);
            hasNis = d2 instanceof Double;
            nisD2 = hasNis ? (Double) d2 : Double.NaN;
            Object dof = get(loc, NIS_DOF);
            nisDof = dof instanceof Integer ? (Integer) dof : 0;
            nisSource = String.valueOf(get(loc, NIS_SOURCE));
            Object ru = get(loc, RANGE_UPDATE);
            Object fo = get(loc, FOLD);
            hasModeSignals = ru instanceof Boolean && fo instanceof Boolean;
            rangeUpdate = ru instanceof Boolean && (Boolean) ru;
            fold = fo instanceof Boolean && (Boolean) fo;
            return this;
        }

        /** The 1-sigma position radius (sqrt of the larger eigenvalue of the xy block), m; NaN without covariance. */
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

    private static final Map<String, Field> FIELDS = new TreeMap<>();

    private static Object get(Object o, String name) {
        if (o == null) {
            return null;
        }
        String key = o.getClass().getName() + "#" + name;
        Field f;
        if (FIELDS.containsKey(key)) {
            f = FIELDS.get(key);
        } else {
            f = null;
            for (Class<?> c = o.getClass(); c != null && f == null; c = c.getSuperclass()) {
                try {
                    f = c.getDeclaredField(name);
                    f.setAccessible(true);
                } catch (NoSuchFieldException e) {
                    f = null;
                }
            }
            FIELDS.put(key, f);
        }
        if (f == null) {
            return null;
        }
        try {
            return f.get(o);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(e);
        }
    }

    private static double dbl(Object o, String name) {
        Object v = get(o, name);
        return v instanceof Number ? ((Number) v).doubleValue() : Double.NaN;
    }

    private static boolean bool(Object o, String name) {
        Object v = get(o, name);
        return v instanceof Boolean && (Boolean) v;
    }

    // ---------------------------------------------------------------- scores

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
        if (est.hasNis && !Double.isNaN(est.nisD2) && est.nisDof > 0) {
            nis(est.nisSource, est.nisD2, est.nisDof);
        }
    }

    /** One innovation: {@code d2} with {@code dof} degrees of freedom from {@code source}. */
    public void nis(String source, double d2, int dof) {
        nis.computeIfAbsent(source, k -> new Samples()).add(d2 / dof);
    }

    /**
     * One measurement decision: {@code reason} ("ACCEPTED" or a {@code RejectReason} name) from {@code source}, and
     * whether the truth says the measurement was good (clean geometry, no blocked or moving target, error under
     * {@link #BAD_SIGMA}).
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
     * The 6.14 detector, fed every loop: {@code dtS} since the last call, the true yaw rate and translation speed, and
     * the turn rate the plan asks for.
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
