package org.firstinspires.ftc.teamcode.math;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

import java.util.Arrays;

/** Median of the last N readings (S3 seat: median of 5). */
@PortedFrom("skeleton:logic/sensing/Median.java")
public final class Median {
    private final double[] buf;
    private int count;
    private int next;

    public Median(int n) {
        buf = new double[n];
    }

    public void add(double v) {
        if (Double.isNaN(v)) {
            return;
        }
        buf[next] = v;
        next = (next + 1) % buf.length;
        count = Math.min(count + 1, buf.length);
    }

    public void clear() {
        count = 0;
        next = 0;
    }

    public boolean full() {
        return count == buf.length;
    }

    /** NaN until there is at least one reading. */
    public double value() {
        if (count == 0) {
            return Double.NaN;
        }
        double[] c = Arrays.copyOf(buf, count);
        Arrays.sort(c);
        return count % 2 == 1 ? c[count / 2] : 0.5 * (c[count / 2 - 1] + c[count / 2]);
    }
}
