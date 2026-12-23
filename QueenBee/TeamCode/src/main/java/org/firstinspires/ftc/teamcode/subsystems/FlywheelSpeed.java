package org.firstinspires.ftc.teamcode.subsystems;

/** Flywheel speed over a time window of encoder samples; the hub's own velocity is too coarse at 28 counts per turn. */
public final class FlywheelSpeed {
    /** Enough samples for a 100 ms window at a 2 ms loop. */
    public static final int RING = 64;

    private final double windowSec;
    private final double[] t = new double[RING];
    private final double[] c = new double[RING];
    private int head;
    private int size;
    private double countsPerS;

    public FlywheelSpeed(double windowSec) {
        this.windowSec = windowSec;
    }

    /** A time that does not move forward is ignored. */
    public void add(double nowSec, double ticks) {
        if (Double.isNaN(nowSec) || Double.isNaN(ticks)) {
            return;
        }
        if (size > 0 && nowSec <= t[(head + size - 1) % RING]) {
            return;
        }
        if (size == RING) {
            head = (head + 1) % RING;
            size--;
        }
        int i = (head + size) % RING;
        t[i] = nowSec;
        c[i] = ticks;
        size++;
        while (size > 2 && nowSec - t[head] > windowSec) {
            head = (head + 1) % RING;
            size--;
        }
        double dt = nowSec - t[head];
        if (size >= 2 && dt > 1e-4) {
            countsPerS = (ticks - c[head]) / dt;
        }
    }

    public void reset() {
        head = 0;
        size = 0;
        countsPerS = 0.0;
    }

    public double countsPerS() {
        return countsPerS;
    }

    public boolean valid() {
        return size >= 2;
    }
}
