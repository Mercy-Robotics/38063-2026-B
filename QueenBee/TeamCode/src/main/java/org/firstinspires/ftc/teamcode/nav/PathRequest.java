package org.firstinspires.ftc.teamcode.nav;

/**
 * One path question: a start and a goal pose around the static keep-outs and up to {@link #MAX_OBSTACLES} robot
 * circles. Preallocated, copied by value into a worker job. Field meters, radians, match seconds.
 */
public final class PathRequest {
    public static final int MAX_OBSTACLES = 4;

    public long seq;
    public double startXM;
    public double startYM;
    public double startHeadingRad;
    /** Measured start velocity (aims the path's first handle). */
    public double startVxMps;
    public double startVyMps;
    public double goalXM;
    public double goalYM;
    public double goalHeadingRad;
    /** Red alliance. */
    public boolean red = true;
    public int obstacleCount;
    public final double[] obstacleX = new double[MAX_OBSTACLES];
    public final double[] obstacleY = new double[MAX_OBSTACLES];
    /** Keep-out radius: track size, ours, and the sigma margin (m). */
    public final double[] obstacleR = new double[MAX_OBSTACLES];
    /** The circle is ignored after this (match s). */
    public final double[] obstacleToS = new double[MAX_OBSTACLES];

    public void clear() {
        seq = 0;
        startXM = 0.0;
        startYM = 0.0;
        startHeadingRad = 0.0;
        startVxMps = 0.0;
        startVyMps = 0.0;
        goalXM = 0.0;
        goalYM = 0.0;
        goalHeadingRad = 0.0;
        red = true;
        obstacleCount = 0;
        for (int i = 0; i < MAX_OBSTACLES; i++) {
            obstacleX[i] = 0.0;
            obstacleY[i] = 0.0;
            obstacleR[i] = 0.0;
            obstacleToS[i] = 0.0;
        }
    }

    public void copyFrom(PathRequest o) {
        seq = o.seq;
        startXM = o.startXM;
        startYM = o.startYM;
        startHeadingRad = o.startHeadingRad;
        startVxMps = o.startVxMps;
        startVyMps = o.startVyMps;
        goalXM = o.goalXM;
        goalYM = o.goalYM;
        goalHeadingRad = o.goalHeadingRad;
        red = o.red;
        obstacleCount = o.obstacleCount;
        System.arraycopy(o.obstacleX, 0, obstacleX, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleY, 0, obstacleY, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleR, 0, obstacleR, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleToS, 0, obstacleToS, 0, MAX_OBSTACLES);
    }
}
