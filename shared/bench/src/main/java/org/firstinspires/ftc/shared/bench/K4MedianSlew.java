package org.firstinspires.ftc.shared.bench;

/**
 * K4: a median of 5 plus a slew limit (TEST-PLAN.md 8.4 FL-03), the per-sensor filter shape. Inputs come from a
 * synthetic table filled once in setup by a fixed linear congruential sequence.
 */
public final class K4MedianSlew implements Kernel {
    static final int TABLE = 1024;
    static final double MAX_STEP = 0.05;

    private double[] table;
    private double[] previous;

    @Override
    public String id() {
        return "K4";
    }

    @Override
    public void setup() {
        table = new double[TABLE];
        previous = new double[TABLE];
        long seed = 12345;
        for (int j = 0; j < TABLE; j++) {
            seed = seed * 6364136223846793005L + 1442695040888963407L;
            table[j] = ((seed >>> 11) & 0xFFFF) / 65536.0;
            seed = seed * 6364136223846793005L + 1442695040888963407L;
            previous[j] = ((seed >>> 11) & 0xFFFF) / 65536.0;
        }
    }

    @Override
    public long call(int i) {
        int m = TABLE - 1;
        double a = table[i & m];
        double b = table[(i + 1) & m];
        double c = table[(i + 2) & m];
        double d = table[(i + 3) & m];
        double e = table[(i + 4) & m];
        double t;
        // a sorting network for the median of 5
        if (a > b) { t = a; a = b; b = t; }
        if (d > e) { t = d; d = e; e = t; }
        if (a > c) { t = a; a = c; c = t; }
        if (b > c) { t = b; b = c; c = t; }
        if (a > d) { t = a; a = d; d = t; }
        if (c > d) { t = c; c = d; d = t; }
        if (b > e) { t = b; b = e; e = t; }
        if (b > c) { t = b; b = c; c = t; }
        double median = c;
        double prev = previous[i & m];
        double step = median - prev;
        if (step > MAX_STEP) {
            step = MAX_STEP;
        } else if (step < -MAX_STEP) {
            step = -MAX_STEP;
        }
        return Double.doubleToLongBits(prev + step);
    }

    @Override
    public int callsPerRun() {
        return 20_000_000;
    }

    @Override
    public int warmupCalls() {
        return 10_000_000;
    }

    @Override
    public long expectedChecksum() {
        return Checksums.K4;
    }
}
