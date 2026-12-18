package org.firstinspires.ftc.teamcode.nav;

/**
 * What the drive should do this loop (AUTONOMY.md 3): written at step 7 by the AUTO executor or the autonomy, read at
 * step 10 by the navigation drive step (path follow or finishing move, then the avoidance filter). One preallocated
 * object shared by the two, made by the wiring. Field meters and radians. Contract file: only the integrator changes it.
 */
public final class DriveGoal {
    /** Do nothing here (the drive step's own default: sticks in TeleOp, hold in AUTO). */
    public static final int MODE_NONE = 0;
    /** Hold the current pose. */
    public static final int MODE_HOLD = 1;
    /** Follow the planned path {@link #pathSeq} to the goal pose. */
    public static final int MODE_PATH = 2;
    /** A short finishing move straight to the goal pose (DriveToPose or DockController). */
    public static final int MODE_POSE = 3;

    public int mode = MODE_NONE;
    public double goalXM;
    public double goalYM;
    public double goalHeadingRad;
    /** The {@code PathResult.seq} to follow in {@link #MODE_PATH} (0 = plan one). */
    public long pathSeq;
    /** Speed cap as a fraction of full (1 = none). */
    public double speedCap = 1.0;
    /** The lift is up (the lower acceleration cap). */
    public boolean liftUp;
    /** Position and heading tolerance for "arrived". */
    public double tolM = 0.03;
    public double tolRad = 0.05;
    /** The task that set this goal (a {@code TaskKind} ordinal; -1 = none), for logs. */
    public int taskKind = -1;

    public void clear() {
        mode = MODE_NONE;
        goalXM = 0.0;
        goalYM = 0.0;
        goalHeadingRad = 0.0;
        pathSeq = 0;
        speedCap = 1.0;
        liftUp = false;
        tolM = 0.03;
        tolRad = 0.05;
        taskKind = -1;
    }

    public void copyFrom(DriveGoal o) {
        mode = o.mode;
        goalXM = o.goalXM;
        goalYM = o.goalYM;
        goalHeadingRad = o.goalHeadingRad;
        pathSeq = o.pathSeq;
        speedCap = o.speedCap;
        liftUp = o.liftUp;
        tolM = o.tolM;
        tolRad = o.tolRad;
        taskKind = o.taskKind;
    }
}
