package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The odometry history (odometry frame, meters, radians). The heading is stored unwrapped, so interpolation across +/-pi
 * is exact.
 */
public final class OdomHistory extends TimeRing {
    private final double[] x = new double[CAPACITY];
    private final double[] y = new double[CAPACITY];
    private final double[] h = new double[CAPACITY];

    /** Adds one sample. A time before the newest is ignored; an equal time replaces the newest. */
    public void push(long ns, double xM, double yM, double hRad) {
        if (size > 0 && ns < t[head]) {
            return;
        }
        double hu;
        if (size > 0 && ns == t[head]) {
            hu = unwrapNear(size > 1 ? h[prev(head)] : h[head], hRad);
        } else {
            hu = size > 0 ? unwrapNear(h[head], hRad) : hRad;
            advance(ns);
        }
        x[head] = xM;
        y[head] = yM;
        h[head] = hu;
    }

    /** The odometry pose at {@code ns} into {@code out3} (heading wrapped); false (out untouched) outside the ring. */
    public boolean sample(long ns, double[] out3) {
        int i = segmentEnd(ns);
        if (i < 0) {
            return false;
        }
        double u = fraction(i, ns);
        out3[0] = lerp(x, i, u);
        out3[1] = lerp(y, i, u);
        out3[2] = Angles.normalize(lerp(h, i, u));
        return true;
    }

    /** The largest speed (m/s) of any segment that overlaps [fromNs, toNs]; 0 if none. */
    public double maxSpeedMps(long fromNs, long toNs) {
        double best = 0.0;
        int i = head;
        for (int k = 1; k < size && t[i] >= fromNs; k++) {
            int j = prev(i);
            if (t[j] <= toNs) {
                double v = segmentSpeed(i);
                if (v > best) {
                    best = v;
                }
            }
            i = j;
        }
        return best;
    }

    /** The speed (m/s) of the segment that holds {@code ns}; NaN outside the ring. */
    public double speedAtMps(long ns) {
        int i = size < 2 ? -1 : segmentEnd(ns);
        return i < 0 ? Double.NaN : segmentSpeed(i);
    }

    /** The signed turn rate (rad/s) of the segment that holds {@code ns}; NaN outside the ring. */
    public double turnRateAtRadPerS(long ns) {
        int i = size < 2 ? -1 : segmentEnd(ns);
        return i < 0 ? Double.NaN : (h[i] - h[prev(i)]) / ((t[i] - t[prev(i)]) * 1e-9);
    }

    /** The unwrapped heading (rad) at {@code ns}; NaN outside the ring. */
    public double unwrappedHeadingRad(long ns) {
        int i = segmentEnd(ns);
        return i < 0 ? Double.NaN : lerp(h, i, fraction(i, ns));
    }

    private double segmentSpeed(int i) {
        int j = prev(i);
        double dt = (t[i] - t[j]) * 1e-9;
        return Math.sqrt((x[i] - x[j]) * (x[i] - x[j]) + (y[i] - y[j]) * (y[i] - y[j])) / dt;
    }

    private static double unwrapNear(double ref, double a) {
        return ref + Angles.normalize(a - ref);
    }
}
