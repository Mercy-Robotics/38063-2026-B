package org.firstinspires.ftc.teamcode.localization;

/** The turret and lift history, so each camera frame is matched to their positions at its capture time. */
public final class MechanismHistory extends TimeRing {
    /** A turret rate under this (rad/s) has no direction: a reversal needs a rate above it on both sides. */
    public static final double REVERSAL_MIN_RATE_RAD_PER_S = 0.05;

    /** One interpolated sample. */
    public static final class MechSample {
        public double turretRad;
        public double liftM;
        public boolean turretValid;
        public boolean liftValid;
    }

    /** Continuous: it never wraps (the stops are at +/-200 deg). */
    private final double[] turret = new double[CAPACITY];
    private final double[] lift = new double[CAPACITY];
    private final boolean[] turretOk = new boolean[CAPACITY];
    private final boolean[] liftOk = new boolean[CAPACITY];
    private double lastRate;
    private int lastSign;
    private long lastReversal = Long.MIN_VALUE;

    /** Empties the ring and forgets the last reversal. */
    @Override
    public void clear() {
        super.clear();
        lastRate = 0.0;
        lastSign = 0;
        lastReversal = Long.MIN_VALUE;
    }

    /** Adds one sample. A time before the newest is ignored; an equal time replaces the newest. */
    public void push(long ns, double turretRad, double liftM, boolean turretValid, boolean liftValid) {
        if (size > 0 && ns < t[head]) {
            return;
        }
        if (size == 0) {
            advance(ns);
        } else if (ns > t[head]) {
            lastRate = (turretRad - turret[head]) / ((ns - t[head]) * 1e-9);
            int sign = lastRate > REVERSAL_MIN_RATE_RAD_PER_S ? 1 : lastRate < -REVERSAL_MIN_RATE_RAD_PER_S ? -1 : 0;
            if (sign != 0) {
                if (lastSign != 0 && sign != lastSign) {
                    lastReversal = t[head]; // the turn point: the end of the last segment in the old direction
                }
                lastSign = sign;
            }
            advance(ns);
        }
        turret[head] = turretRad;
        lift[head] = liftM;
        turretOk[head] = turretValid;
        liftOk[head] = liftValid;
    }

    /** The interpolated sample at {@code ns}, valid only if both neighbors are; false (out untouched) outside the ring. */
    public boolean sample(long ns, MechSample out) {
        int i = segmentEnd(ns);
        if (i < 0) {
            return false;
        }
        double u = fraction(i, ns);
        int j = u == 1.0 ? i : prev(i);
        out.turretRad = lerp(turret, i, u);
        out.liftM = lerp(lift, i, u);
        out.turretValid = turretOk[i] && turretOk[j];
        out.liftValid = liftOk[i] && liftOk[j];
        return true;
    }

    /** The turret angle (rad) at {@code ns}; NaN outside the ring. */
    public double turretAtRad(long ns) {
        int i = segmentEnd(ns);
        return i < 0 ? Double.NaN : lerp(turret, i, fraction(i, ns));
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
        for (int k = 1; k < size && t[i] >= fromNs; k++) {
            int j = prev(i);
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
}
