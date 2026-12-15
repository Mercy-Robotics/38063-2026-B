package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The odometry history (LOCALIZATION.md 3.4, 8.3, 16): a 128-slot ring of (sample ns, x, y, heading) in the odometry
 * frame (meters, radians), about 1.5 s at up to 85 Hz. The heading is stored unwrapped (each push adds the short way
 * from the last one), so interpolation across +/-pi is exact. {@link #sample} interpolates linearly; a time outside the
 * ring is refused. {@link #maxTurnRateRadPerS} and {@link #maxSpeedMps} give the largest segment rate over a window
 * (the gate rule of championship L4: the worst rate over exposure plus latency, never the value at one instant).
 * The field pose at a past time is the CURRENT offset applied to the stored odometry pose (section 8.4: T o odo(t_cap)).
 * No allocation after construction. Pure Java.
 */
@PortedFrom("skeleton:logic/vision/PoseHistory.java")
public final class OdomHistory {
    /** Slots (LOCALIZATION.md 15). */
    public static final int CAPACITY = 128;

    private final long[] t = new long[CAPACITY];
    private final double[] x = new double[CAPACITY];
    private final double[] y = new double[CAPACITY];
    private final double[] h = new double[CAPACITY];
    private int head = -1;
    private int size;

    /** Empties the ring (a re-seed after a Pinpoint loss, a new OpMode). */
    public void clear() {
        head = -1;
        size = 0;
    }

    /** Samples held. */
    public int size() {
        return size;
    }

    /**
     * Adds one odometry sample. A time at or before the newest is ignored (the newest is replaced on an equal time);
     * the oldest sample is overwritten when the ring is full.
     */
    public void push(long ns, double xM, double yM, double hRad) {
        if (size > 0 && ns <= t[head]) {
            if (ns == t[head]) {
                x[head] = xM;
                y[head] = yM;
                h[head] = unwrapNear(size > 1 ? h[prev(head)] : h[head], hRad);
            }
            return;
        }
        double hu = size > 0 ? unwrapNear(h[head], hRad) : hRad;
        head = (head + 1) % CAPACITY;
        t[head] = ns;
        x[head] = xM;
        y[head] = yM;
        h[head] = hu;
        if (size < CAPACITY) {
            size++;
        }
    }

    /** The newest sample time, or {@link Long#MIN_VALUE} when empty. */
    public long newestNs() {
        return size == 0 ? Long.MIN_VALUE : t[head];
    }

    /** The oldest sample time, or {@link Long#MAX_VALUE} when empty. */
    public long oldestNs() {
        return size == 0 ? Long.MAX_VALUE : t[oldest()];
    }

    /**
     * The odometry pose at {@code ns}, interpolated linearly, into {@code out3} (x, y in meters, heading wrapped to
     * (-pi, pi]).
     *
     * @return false (out untouched) when {@code ns} is before the oldest or after the newest sample
     */
    public boolean sample(long ns, double[] out3) {
        if (size == 0 || ns > t[head] || ns < t[oldest()]) {
            return false;
        }
        int i = head;
        if (ns == t[i]) {
            out3[0] = x[i];
            out3[1] = y[i];
            out3[2] = Angles.normalize(h[i]);
            return true;
        }
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[j] <= ns) {
                double u = (double) (ns - t[j]) / (double) (t[i] - t[j]);
                out3[0] = x[j] + (x[i] - x[j]) * u;
                out3[1] = y[j] + (y[i] - y[j]) * u;
                out3[2] = Angles.normalize(h[j] + (h[i] - h[j]) * u);
                return true;
            }
            i = j;
        }
        return false;
    }

    /** The largest |turn rate| (rad/s) of any ring segment that overlaps [fromNs, toNs]; 0 if none. */
    public double maxTurnRateRadPerS(long fromNs, long toNs) {
        return maxRate(fromNs, toNs, true);
    }

    /** The largest speed (m/s) of any ring segment that overlaps [fromNs, toNs]; 0 if none. */
    public double maxSpeedMps(long fromNs, long toNs) {
        return maxRate(fromNs, toNs, false);
    }

    /** The speed (m/s) of the segment that holds {@code ns}; NaN outside the ring. */
    public double speedAtMps(long ns) {
        int i = segmentEnd(ns);
        if (i < 0) {
            return Double.NaN;
        }
        int j = prev(i);
        double dt = (t[i] - t[j]) * 1e-9;
        return Math.sqrt((x[i] - x[j]) * (x[i] - x[j]) + (y[i] - y[j]) * (y[i] - y[j])) / dt;
    }

    /** The turn rate (rad/s, signed) of the segment that holds {@code ns}; NaN outside the ring. */
    public double turnRateAtRadPerS(long ns) {
        int i = segmentEnd(ns);
        if (i < 0) {
            return Double.NaN;
        }
        int j = prev(i);
        return (h[i] - h[j]) / ((t[i] - t[j]) * 1e-9);
    }

    /** Unwrapped heading (rad) at {@code ns} (interpolated); NaN outside the ring. For rate sums with the turret. */
    public double unwrappedHeadingRad(long ns) {
        if (size == 0 || ns > t[head] || ns < t[oldest()]) {
            return Double.NaN;
        }
        int i = head;
        if (ns == t[i]) {
            return h[i];
        }
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[j] <= ns) {
                double u = (double) (ns - t[j]) / (double) (t[i] - t[j]);
                return h[j] + (h[i] - h[j]) * u;
            }
            i = j;
        }
        return Double.NaN;
    }

    /** Sample {@code k} counted back from the newest (0 = newest): its time. */
    public long timeAt(int k) {
        return t[(head - k + CAPACITY) % CAPACITY];
    }

    private double maxRate(long fromNs, long toNs, boolean turn) {
        double best = 0.0;
        int i = head;
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[i] < fromNs) {
                break;
            }
            if (t[j] <= toNs) {
                double dt = (t[i] - t[j]) * 1e-9;
                double v = turn ? Math.abs(h[i] - h[j]) / dt
                        : Math.sqrt((x[i] - x[j]) * (x[i] - x[j]) + (y[i] - y[j]) * (y[i] - y[j])) / dt;
                if (v > best) {
                    best = v;
                }
            }
            i = j;
        }
        return best;
    }

    /** The index of the newer end of the segment that holds {@code ns}, or -1. */
    private int segmentEnd(long ns) {
        if (size < 2 || ns > t[head] || ns < t[oldest()]) {
            return -1;
        }
        int i = head;
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[j] <= ns) {
                return i;
            }
            i = j;
        }
        return -1;
    }

    private int oldest() {
        return (head - size + 1 + CAPACITY) % CAPACITY;
    }

    private static int prev(int i) {
        return (i - 1 + CAPACITY) % CAPACITY;
    }

    private static double unwrapNear(double ref, double a) {
        return ref + Angles.normalize(a - ref);
    }
}
