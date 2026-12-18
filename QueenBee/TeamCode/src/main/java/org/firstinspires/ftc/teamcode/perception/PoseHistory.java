package org.firstinspires.ftc.teamcode.perception;

/**
 * The localization output of the last {@link #CAPACITY} loops (loop-clock ns, x, y, heading, turn rate), so every
 * webcam frame is placed with the pose at its capture time (AUTONOMY.md 5.3: latency about 60 to 90 ms [est], 7 to
 * 11 cm at 1.2 m/s). Filled from {@code RobotState} at step 6, so it replays from the logged inputs. Preallocated ring,
 * allocation-free.
 */
public final class PoseHistory {
    /** About 1.3 s at a 10 ms loop, 0.6 s at 5 ms: longer than any capture-to-use latency. */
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

    /** Adds this loop's pose (stamps must not go backward; an equal or older stamp replaces the newest entry). */
    public void add(long tNs, double xM, double yM, double headingRad, double omegaRadPerS) {
        if (count > 0 && tNs <= ns[head]) {
            x[head] = xM;
            y[head] = yM;
            h[head] = headingRad;
            w[head] = omegaRadPerS;
            return;
        }
        head = (head + 1) % CAPACITY;
        ns[head] = tNs;
        x[head] = xM;
        y[head] = yM;
        h[head] = headingRad;
        w[head] = omegaRadPerS;
        if (count < CAPACITY) {
            count++;
        }
    }

    /**
     * The pose at {@code tNs} into {@code out} (x, y, heading, turn rate), linear between the two entries around it
     * (heading on the short arc); the newest entry for a later stamp, the oldest for a stamp up to
     * {@link #STALE_SLACK_NS} older. False (and {@code out} untouched) when empty or too old.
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
