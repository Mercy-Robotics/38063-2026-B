package org.firstinspires.ftc.teamcode.nav;

/**
 * One planned path (AUTONOMY.md 7): Pedro-free cubic Bezier segments as control points (4 per segment, end points
 * shared), which {@code drive/PedroBridge} turns into a chain. Preallocated. Field meters, radians. Contract file: only
 * the integrator changes it.
 */
public final class PathResult {
    public static final int MAX_SEGMENTS = 8;
    public static final int MAX_POINTS = 3 * MAX_SEGMENTS + 1;

    public static final int OK = 0;
    public static final int NO_PATH = 1;
    public static final int LATE = 2;
    public static final int FROM_CACHE = 3;
    public static final int THREW = 4;

    public boolean valid;
    /** The request's sequence number. */
    public long seq;
    /** {@link #OK}, {@link #NO_PATH}, {@link #LATE}, {@link #FROM_CACHE}, or {@link #THREW}. */
    public int reason;
    public int segmentCount;
    public final double[] pointX = new double[MAX_POINTS];
    public final double[] pointY = new double[MAX_POINTS];
    public double endHeadingRad;
    /** Planned duration (mean, s) and length (m). */
    public double durationS;
    public double lengthM;

    public void clear() {
        valid = false;
        seq = 0;
        reason = NO_PATH;
        segmentCount = 0;
        for (int i = 0; i < MAX_POINTS; i++) {
            pointX[i] = 0.0;
            pointY[i] = 0.0;
        }
        endHeadingRad = 0.0;
        durationS = 0.0;
        lengthM = 0.0;
    }

    public void copyFrom(PathResult o) {
        valid = o.valid;
        seq = o.seq;
        reason = o.reason;
        segmentCount = o.segmentCount;
        System.arraycopy(o.pointX, 0, pointX, 0, MAX_POINTS);
        System.arraycopy(o.pointY, 0, pointY, 0, MAX_POINTS);
        endHeadingRad = o.endHeadingRad;
        durationS = o.durationS;
        lengthM = o.lengthM;
    }
}
