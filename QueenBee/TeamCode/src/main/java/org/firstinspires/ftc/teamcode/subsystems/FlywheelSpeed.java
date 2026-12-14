package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

import java.util.ArrayDeque;

/**
 * Timestamp-based flywheel speed from encoder positions (spec-shooter.md 6: the 28-count encoder over a 100 ms window resolves
 * 0.9% at 2,450 rpm). Keeps (time, ticks) samples and reports rpm over the newest window. Pure Java.
 */
@PortedFrom("skeleton:logic/shooter/FlywheelSpeed.java")
public final class FlywheelSpeed {
    private final double ticksPerRev;
    private final double windowSec;
    private final ArrayDeque<double[]> samples = new ArrayDeque<>();
    private double rpm;

    public FlywheelSpeed(double ticksPerRev, double windowSec) {
        this.ticksPerRev = ticksPerRev;
        this.windowSec = windowSec;
    }

    public void add(double nowSec, double ticks) {
        samples.addLast(new double[]{nowSec, ticks});
        while (samples.size() > 2 && nowSec - samples.peekFirst()[0] > windowSec) {
            samples.pollFirst();
        }
        double[] first = samples.peekFirst();
        double dt = nowSec - first[0];
        if (dt > 1e-4) {
            rpm = (ticks - first[1]) / ticksPerRev / dt * 60.0;
        }
    }

    public void reset() {
        samples.clear();
        rpm = 0.0;
    }

    public double rpm() {
        return rpm;
    }
}
