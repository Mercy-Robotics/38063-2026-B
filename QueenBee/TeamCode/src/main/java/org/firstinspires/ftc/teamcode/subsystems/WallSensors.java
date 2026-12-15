package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * The four wall range sensors as ranges (LOCALIZATION.md 9.2, 9.5, 9.8): converts each fresh raw reading to meters
 * ({@code r = gain * raw + offset}; volts for the analog lasers, mm for the REV 2m), stamps it at the read time less
 * the latency, and keeps a short ring of ranges per face for the docking servo ({@link #rangeM}, the median of the
 * newest samples) and the stuck check ({@link #sameRawForNs}). Faces use the {@link WallSensorInputs} order (FRONT,
 * LEFT, RIGHT, REAR). Prediction-based flags (blocked, read-through) live in {@code WallUpdate}, which needs the pose.
 * Pure Java; no allocation after construction.
 */
public final class WallSensors {
    /** Samples kept per face. */
    public static final int RING = 8;
    private static final int FACES = WallSensorInputs.FACES;

    private final double[] gain = new double[FACES];
    private final double[] offsetM = new double[FACES];
    private final double[] minM = new double[FACES];
    private final double[] maxM = new double[FACES];
    private long latencyNs;

    private final long[][] t = new long[FACES][RING];
    private final double[][] r = new double[FACES][RING];
    private final int[] head = {-1, -1, -1, -1};
    private final int[] size = new int[FACES];
    private final double[] lastRaw = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final long[] rawSinceNs = new long[FACES];
    private final boolean[] freshNow = new boolean[FACES];
    private final double[] med = new double[RING];

    public WallSensors() {
        for (int f = 0; f < FACES; f++) {
            gain[f] = 1.0;
            minM[f] = 0.0;
            maxM[f] = Double.POSITIVE_INFINITY;
        }
    }

    /**
     * The conversion of one face: {@code range_m = gainMPerUnit * raw + offsetM}, valid in [minM, maxM].
     */
    public void setCalibration(int face, double gainMPerUnit, double offsetM, double minM, double maxM) {
        gain[face] = gainMPerUnit;
        this.offsetM[face] = offsetM;
        this.minM[face] = minM;
        this.maxM[face] = maxM;
    }

    /** The reading latency (s): a sample's time is its read stamp less this. */
    public void setLatencyS(double s) {
        latencyNs = (long) (s * 1e9);
    }

    /** Forgets every sample (a new OpMode). */
    public void clear() {
        for (int f = 0; f < FACES; f++) {
            head[f] = -1;
            size[f] = 0;
            lastRaw[f] = Double.NaN;
            rawSinceNs[f] = 0L;
            freshNow[f] = false;
        }
    }

    /** Clears one face's ring (the facing wall changed). */
    public void clearFace(int face) {
        head[face] = -1;
        size[face] = 0;
    }

    /** One loop: converts and stores every fresh, connected sample. */
    public void update(WallSensorInputs in) {
        for (int f = 0; f < FACES; f++) {
            freshNow[f] = false;
            if (!in.connected[f] || !in.fresh[f]) {
                continue;
            }
            double raw = in.raw[f];
            if (Double.isNaN(raw) || Double.isInfinite(raw)) {
                continue;
            }
            long ns = in.sampleNs[f] - latencyNs;
            if (raw != lastRaw[f] || Double.isNaN(lastRaw[f])) {
                lastRaw[f] = raw;
                rawSinceNs[f] = ns;
            }
            if (size[f] > 0 && ns <= t[f][head[f]]) {
                continue;
            }
            head[f] = (head[f] + 1) % RING;
            t[f][head[f]] = ns;
            r[f][head[f]] = gain[f] * raw + offsetM[f];
            if (size[f] < RING) {
                size[f]++;
            }
            freshNow[f] = true;
        }
    }

    /** A new sample was stored for this face this loop. */
    public boolean freshThisLoop(int face) {
        return freshNow[face];
    }

    /** Samples held for a face. */
    public int count(int face) {
        return size[face];
    }

    /** Sample {@code k} back from the newest (0 = newest): its range (m). */
    public double rangeAtM(int face, int k) {
        return r[face][(head[face] - k + RING) % RING];
    }

    /** Sample {@code k} back from the newest: its time (ns, latency removed). */
    public long timeAtNs(int face, int k) {
        return t[face][(head[face] - k + RING) % RING];
    }

    /** The newest range (m), NaN if none. */
    public double latestM(int face) {
        return size[face] == 0 ? Double.NaN : r[face][head[face]];
    }

    /** True when the newest range is inside the face's valid band. */
    public boolean inBand(int face) {
        double v = latestM(face);
        return v >= minM[face] && v <= maxM[face];
    }

    public double minM(int face) {
        return minM[face];
    }

    public double maxM(int face) {
        return maxM[face];
    }

    /**
     * The raw median range (m) of the samples newer than {@code nowNs - windowNs} (9.8, for docking), NaN if none.
     */
    public double rangeM(int face, long nowNs, long windowNs) {
        int n = 0;
        for (int k = 0; k < size[face]; k++) {
            int i = (head[face] - k + RING) % RING;
            if (nowNs - t[face][i] > windowNs) {
                break;
            }
            med[n++] = r[face][i];
        }
        return median(med, n);
    }

    /** How long (ns) the raw value has not changed, up to {@code nowNs}; 0 if never read. */
    public long sameRawForNs(int face, long nowNs) {
        return Double.isNaN(lastRaw[face]) ? 0L : nowNs - rawSinceNs[face];
    }

    /** The median of the first {@code n} values of {@code a} (sorted in place); NaN if {@code n} is 0. */
    public static double median(double[] a, int n) {
        if (n <= 0) {
            return Double.NaN;
        }
        for (int i = 1; i < n; i++) {
            double v = a[i];
            int j = i - 1;
            while (j >= 0 && a[j] > v) {
                a[j + 1] = a[j];
                j--;
            }
            a[j + 1] = v;
        }
        return (n & 1) == 1 ? a[n / 2] : 0.5 * (a[n / 2 - 1] + a[n / 2]);
    }
}
