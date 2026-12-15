package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Windowed flywheel speed from encoder positions and sample times (spec-shooter.md 6: the 28-count encoder over a 100 ms
 * window resolves 0.9% at 2,450 rpm). Keeps (time, counts) samples in a fixed ring and reports the speed over the newest
 * window that spans at least two samples. The Kinetic {@code FLYWHEEL} control is fed this speed in place of the hub's
 * 16-bit velocity (KINETIC-PLAN.md 11.1; M5-PLAN.md section 4). Allocation-free (M5 replaced the skeleton's deque).
 */
@PortedFrom("skeleton:logic/shooter/FlywheelSpeed.java")
public final class FlywheelSpeed {
    /** Ring size: enough samples for a 100 ms window at a 2 ms loop. */
    public static final int RING = 64;

    private final double ticksPerRev;
    private final double windowSec;
    private final double[] t = new double[RING];
    private final double[] c = new double[RING];
    private int head;
    private int size;
    private double countsPerS;

    /**
     * @param ticksPerRev counts per revolution of the shaft whose speed is wanted
     * @param windowSec   the window (s)
     */
    public FlywheelSpeed(double ticksPerRev, double windowSec) {
        this.ticksPerRev = ticksPerRev;
        this.windowSec = windowSec;
    }

    /** One sample: the loop time (s) and the encoder count. A time that does not move forward is ignored. */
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

    /** Counts per second over the window. */
    public double countsPerS() {
        return countsPerS;
    }

    /** Revolutions per second of the shaft. */
    public double revPerS() {
        return countsPerS / ticksPerRev;
    }

    /** Radians per second of the shaft. */
    public double radPerS() {
        return revPerS() * 2.0 * Math.PI;
    }

    /** Revolutions per minute of the shaft. */
    public double rpm() {
        return revPerS() * 60.0;
    }

    /** True once two samples span part of a window. */
    public boolean valid() {
        return size >= 2;
    }
}
