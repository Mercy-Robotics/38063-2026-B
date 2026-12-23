package org.firstinspires.ftc.teamcode.perception;

/** The pose of the last {@link #CAPACITY} loops, so a webcam frame is placed with the pose at its capture time. */
public final class PoseHistory {
    /** 0.6 s at a 5 ms loop: longer than any capture-to-use latency. */
    public static final int CAPACITY = 128;
    /** A capture stamp older than the oldest entry by more than this is refused. */
    public static final long STALE_SLACK_NS = 50_000_000L;

    private final long[] ns = new long[CAPACITY];
    private final double[] x = new double[CAPACITY];
    private final double[] y = new double[CAPACITY];
    private final double[] h = new double[CAPACITY];
    private final double[] w = new double[CAPACITY];
    private int head = -1;
    private int count;

    public void clear() {
        head = -1;
        count = 0;
    }

    public int size() {
        return count;
    }

    /** Adds this loop's pose; an equal or older stamp replaces the newest entry. */
    public void add(long tNs, double xM, double yM, double headingRad, double omegaRadPerS) {
        if (count == 0 || tNs > ns[head]) {
            head = (head + 1) % CAPACITY;
            ns[head] = tNs;
            count = Math.min(count + 1, CAPACITY);
        }
        x[head] = xM;
        y[head] = yM;
        h[head] = headingRad;
        w[head] = omegaRadPerS;
    }

    /**
     * The pose at {@code tNs} into {@code out} (x, y, heading, turn rate), interpolated; the newest entry for a later
     * stamp, the oldest for one up to {@link #STALE_SLACK_NS} older. False when empty or too old.
     */
    public boolean at(long tNs, double[] out) {
        if (count == 0) {
            return false;
        }
        if (tNs >= ns[head]) {
            copy(head, out);
            return true;
        }
        int oldest = (head - count + 1 + CAPACITY) % CAPACITY;
        if (tNs <= ns[oldest]) {
            if (ns[oldest] - tNs > STALE_SLACK_NS) {
                return false;
            }
            copy(oldest, out);
            return true;
        }
        int i = head;
        for (int k = 1; k < count; k++) {
            int j = (i - 1 + CAPACITY) % CAPACITY;
            if (ns[j] <= tNs) {
                double s = (double) (tNs - ns[j]) / (double) (ns[i] - ns[j]);
                out[0] = x[j] + s * (x[i] - x[j]);
                out[1] = y[j] + s * (y[i] - y[j]);
                double dh = h[i] - h[j];
                while (dh > Math.PI) {
                    dh -= 2.0 * Math.PI;
                }
                while (dh < -Math.PI) {
                    dh += 2.0 * Math.PI;
                }
                out[2] = h[j] + s * dh;
                out[3] = w[j] + s * (w[i] - w[j]);
                return true;
            }
            i = j;
        }
        copy(oldest, out);
        return true;
    }

    private void copy(int i, double[] out) {
        out[0] = x[i];
        out[1] = y[i];
        out[2] = h[i];
        out[3] = w[i];
    }
}
