package org.firstinspires.ftc.teamcode.shot;

/**
 * The predicted arc of run B (SHOT-PHYSICS.md 9.6, 18): {@link #POINTS} positions equally spaced in time from the
 * release to the target plane (or the floor), as x, y, z floats in frame F (m), from the flight model's stored steps.
 * Used by the display ({@code Shot/Arc3d}), the obstacle check, and the G410 path check; logged only at each shot.
 * Preallocated; {@link #fill} is allocation-free.
 */
public final class ShotArc {
    public static final int POINTS = 60;
    public final float[] xyz = new float[3 * POINTS];
    /** Points filled (0 or {@link #POINTS}). */
    public int count;

    /** Samples the flight model's last run (it must have kept its step history). */
    public void fill(FlightModel f) {
        f.sampleArc(POINTS, xyz);
        count = POINTS;
    }

    public void clear() {
        count = 0;
    }

    public void copyFrom(ShotArc o) {
        System.arraycopy(o.xyz, 0, xyz, 0, xyz.length);
        count = o.count;
    }

    public double x(int i) {
        return xyz[3 * i];
    }

    public double y(int i) {
        return xyz[3 * i + 1];
    }

    public double z(int i) {
        return xyz[3 * i + 2];
    }
}
