package org.firstinspires.ftc.teamcode.nav;

/**
 * One path question (AUTONOMY.md 7): from a pose to a goal around the static keep-outs and up to
 * {@link #MAX_OBSTACLES} time-windowed obstacle circles (robot tracks). Preallocated, copied by value into a worker
 * job. Field meters, radians, match seconds. Contract file: only the integrator changes it.
 */
public final class PathRequest {
    public static final int MAX_OBSTACLES = 4;

    public long seq;
    public double startXM;
    public double startYM;
    public double startHeadingRad;
    /** Measured start velocity (the velocity-seeded first handle, AUTO-PLANNER.md 9). */
    public double startVxMps;
    public double startVyMps;
    public double goalXM;
    public double goalYM;
    public double goalHeadingRad;
    public boolean liftUp;
    /** AUTO: keep the center-line margin (G402). */
    public boolean autoPeriod;
    /** Red alliance (blue is the half turn). */
    public boolean red = true;
    public int obstacleCount;
    public final double[] obstacleX = new double[MAX_OBSTACLES];
    public final double[] obstacleY = new double[MAX_OBSTACLES];
    /** Keep-out radius (track size + ours + sigma margin, m). */
    public final double[] obstacleR = new double[MAX_OBSTACLES];
    /** Window the circle applies in (match s). */
    public final double[] obstacleFromS = new double[MAX_OBSTACLES];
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
        liftUp = false;
        autoPeriod = false;
        red = true;
        obstacleCount = 0;
        for (int i = 0; i < MAX_OBSTACLES; i++) {
            obstacleX[i] = 0.0;
            obstacleY[i] = 0.0;
            obstacleR[i] = 0.0;
            obstacleFromS[i] = 0.0;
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
        liftUp = o.liftUp;
        autoPeriod = o.autoPeriod;
        red = o.red;
        obstacleCount = o.obstacleCount;
        System.arraycopy(o.obstacleX, 0, obstacleX, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleY, 0, obstacleY, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleR, 0, obstacleR, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleFromS, 0, obstacleFromS, 0, MAX_OBSTACLES);
        System.arraycopy(o.obstacleToS, 0, obstacleToS, 0, MAX_OBSTACLES);
    }
}
