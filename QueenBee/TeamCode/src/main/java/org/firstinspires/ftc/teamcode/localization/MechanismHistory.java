package org.firstinspires.ftc.teamcode.localization;

/**
 * The turret and lift history (LOCALIZATION.md 3.4, 8.3, 8.4, 16): a 128-slot ring of (bulk-read ns, turret angle,
 * lift height, valid flags), so each camera frame is matched to the turret and lift at its capture time.
 * {@link #maxTurretRateRadPerS} gives the worst turret rate over a gate window (championship L4), and
 * {@link #lastReversalNs} the last time the turret changed direction (the backlash hold, 8.6). The turret angle is
 * continuous (it never wraps: the stops are at +/-200 deg). No allocation after construction. Pure Java.
 */
public final class MechanismHistory {
    /** Slots (LOCALIZATION.md 15). */
    public static final int CAPACITY = 128;
    /** A turret rate under this (rad/s) has no direction: a reversal needs a rate above it on both sides. */
    public static final double REVERSAL_MIN_RATE_RAD_PER_S = 0.05;

    /** One interpolated sample. */
    public static final class MechSample {
        public double turretRad;
        public double liftM;
        public boolean turretValid;
        public boolean liftValid;
    }

    private final long[] t = new long[CAPACITY];
    private final double[] turret = new double[CAPACITY];
    private final double[] lift = new double[CAPACITY];
    private final boolean[] turretOk = new boolean[CAPACITY];
    private final boolean[] liftOk = new boolean[CAPACITY];
    private int head = -1;
    private int size;
    private double lastRate;
    private int lastSign;
    private long lastReversal = Long.MIN_VALUE;

    /** Empties the ring and forgets the last reversal. */
    public void clear() {
        head = -1;
        size = 0;
        lastRate = 0.0;
        lastSign = 0;
        lastReversal = Long.MIN_VALUE;
    }

    /** Samples held. */
    public int size() {
        return size;
    }

    /** Adds one sample; a time at or before the newest is ignored (replaced on an equal time). */
    public void push(long ns, double turretRad, double liftM, boolean turretValid, boolean liftValid) {
        if (size > 0 && ns <= t[head]) {
            if (ns == t[head]) {
                turret[head] = turretRad;
                lift[head] = liftM;
                turretOk[head] = turretValid;
                liftOk[head] = liftValid;
            }
            return;
        }
        if (size > 0) {
            double dt = (ns - t[head]) * 1e-9;
            lastRate = (turretRad - turret[head]) / dt;
            int sign = lastRate > REVERSAL_MIN_RATE_RAD_PER_S ? 1 : lastRate < -REVERSAL_MIN_RATE_RAD_PER_S ? -1 : 0;
            if (sign != 0) {
                if (lastSign != 0 && sign != lastSign) {
                    lastReversal = t[head]; // the turn point: the end of the last segment in the old direction
                }
                lastSign = sign;
            }
        }
        head = (head + 1) % CAPACITY;
        t[head] = ns;
        turret[head] = turretRad;
        lift[head] = liftM;
        turretOk[head] = turretValid;
        liftOk[head] = liftValid;
        if (size < CAPACITY) {
            size++;
        }
    }

    /** The newest sample time, or {@link Long#MIN_VALUE} when empty. */
    public long newestNs() {
        return size == 0 ? Long.MIN_VALUE : t[head];
    }

    /**
     * The turret angle and lift height at {@code ns}, interpolated linearly; valid only if both neighbors are valid.
     *
     * @return false (out untouched) outside the ring
     */
    public boolean sample(long ns, MechSample out) {
        if (size == 0 || ns > t[head] || ns < t[oldest()]) {
            return false;
        }
        int i = head;
        if (ns == t[i]) {
            out.turretRad = turret[i];
            out.liftM = lift[i];
            out.turretValid = turretOk[i];
            out.liftValid = liftOk[i];
            return true;
        }
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[j] <= ns) {
                double u = (double) (ns - t[j]) / (double) (t[i] - t[j]);
                out.turretRad = turret[j] + (turret[i] - turret[j]) * u;
                out.liftM = lift[j] + (lift[i] - lift[j]) * u;
                out.turretValid = turretOk[i] && turretOk[j];
                out.liftValid = liftOk[i] && liftOk[j];
                return true;
            }
            i = j;
        }
        return false;
    }

    /** Turret angle (rad) at {@code ns}, interpolated; NaN outside the ring. */
    public double turretAtRad(long ns) {
        if (size == 0 || ns > t[head] || ns < t[oldest()]) {
            return Double.NaN;
        }
        int i = head;
        if (ns == t[i]) {
            return turret[i];
        }
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[j] <= ns) {
                double u = (double) (ns - t[j]) / (double) (t[i] - t[j]);
                return turret[j] + (turret[i] - turret[j]) * u;
            }
            i = j;
        }
        return Double.NaN;
    }

    /** The newest segment's turret rate (rad/s). */
    public double turretRateRadPerS() {
        return lastRate;
    }

    /** The time of the last turret reversal ({@link Long#MIN_VALUE} if none). */
    public long lastReversalNs() {
        return lastReversal;
    }

    /** The largest |turret rate| (rad/s) of any segment that overlaps [fromNs, toNs]; 0 if none. */
    public double maxTurretRateRadPerS(long fromNs, long toNs) {
        double best = 0.0;
        int i = head;
        for (int k = 1; k < size; k++) {
            int j = prev(i);
            if (t[i] < fromNs) {
                break;
            }
            if (t[j] <= toNs) {
                double v = Math.abs(turret[i] - turret[j]) / ((t[i] - t[j]) * 1e-9);
                if (v > best) {
                    best = v;
                }
            }
            i = j;
        }
        return best;
    }

    /** Sample {@code k} counted back from the newest (0 = newest): its time. */
    public long timeAt(int k) {
        return t[(head - k + CAPACITY) % CAPACITY];
    }

    private int oldest() {
        return (head - size + 1 + CAPACITY) % CAPACITY;
    }

    private static int prev(int i) {
        return (i - 1 + CAPACITY) % CAPACITY;
    }
}
