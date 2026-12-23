package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * Converts the four wall sensors' fresh readings to meters and keeps a short ring of ranges per face, in the
 * {@link WallSensorInputs} order.
 */
public final class WallSensors {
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
    private final boolean[] freshNow = new boolean[FACES];
    private final double[] med = new double[RING];

    public WallSensors() {
        for (int f = 0; f < FACES; f++) {
            gain[f] = 1.0;
            minM[f] = 0.0;
            maxM[f] = Double.POSITIVE_INFINITY;
        }
    }

    /** {@code range = gainMPerUnit * raw + offsetM}, valid in [minM, maxM]. */
    public void setCalibration(int face, double gainMPerUnit, double offsetM, double minM, double maxM) {
        gain[face] = gainMPerUnit;
        this.offsetM[face] = offsetM;
        this.minM[face] = minM;
        this.maxM[face] = maxM;
    }

    public void setLatencyS(double s) {
        latencyNs = (long) (s * 1e9);
    }

    public void clear() {
        for (int f = 0; f < FACES; f++) {
            head[f] = -1;
            size[f] = 0;
            freshNow[f] = false;
        }
    }

    public void clearFace(int face) {
        head[face] = -1;
        size[face] = 0;
    }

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

    public boolean freshThisLoop(int face) {
        return freshNow[face];
    }

    public int count(int face) {
        return size[face];
    }

    /** {@code k} samples back from the newest (m). */
    public double rangeAtM(int face, int k) {
        return r[face][(head[face] - k + RING) % RING];
    }

    /** {@code k} samples back from the newest, latency removed. */
    public long timeAtNs(int face, int k) {
        return t[face][(head[face] - k + RING) % RING];
    }

    public double latestM(int face) {
        return size[face] == 0 ? Double.NaN : r[face][head[face]];
    }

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

    /** The median range (m) over the last {@code windowNs}; NaN if none. */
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

    /** Sorts {@code a} in place; NaN if {@code n} is 0. */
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
