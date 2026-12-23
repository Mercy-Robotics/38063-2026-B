package org.firstinspires.ftc.teamcode.shot;

/**
 * The checked arc: {@link #POINTS} positions (x, y, z; m, frame F) equally spaced in time from the release to the
 * crossing.
 */
public final class ShotArc {
    public static final int POINTS = 60;
    public final float[] xyz = new float[3 * POINTS];
    /** 0 or {@link #POINTS}. */
    public int count;

    /** The flight model must have kept its step history. */
    public void fill(FlightModel f) {
        f.sampleArc(POINTS, xyz);
        count = POINTS;
    }

    public void clear() {
        count = 0;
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
