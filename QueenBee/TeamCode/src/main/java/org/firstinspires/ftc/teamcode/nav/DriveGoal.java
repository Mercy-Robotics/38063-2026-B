package org.firstinspires.ftc.teamcode.nav;

/**
 * What the drive should do this loop: written at step 7 by the AUTO executor or the autonomy, read by the navigation
 * drive step. One preallocated object shared by the two. Field meters and radians.
 */
public final class DriveGoal {
    /** The drive step's own default: sticks in TeleOp, hold in AUTO. */
    public static final int MODE_NONE = 0;
    public static final int MODE_HOLD = 1;
    /** Follow a planned path to the goal pose. */
    public static final int MODE_PATH = 2;
    /** A short finishing move straight to the goal pose. */
    public static final int MODE_POSE = 3;

    public int mode = MODE_NONE;
    public double goalXM;
    public double goalYM;
    public double goalHeadingRad;
    /** Speed cap as a fraction of full (1 = none). */
    public double speedCap = 1.0;
    /** Position and heading tolerance for "arrived". */
    public double tolM = 0.03;
    public double tolRad = 0.05;
    /** The task that set this goal (a {@code TaskKind} ordinal; -1 = none). */
    public int taskKind = -1;
    /** The goal lies against our standing partner (its row of balls): close in on it. */
    public boolean besidePartner;

    public void clear() {
        mode = MODE_NONE;
        goalXM = 0.0;
        goalYM = 0.0;
        goalHeadingRad = 0.0;
        speedCap = 1.0;
        tolM = 0.03;
        tolRad = 0.05;
        taskKind = -1;
        besidePartner = false;
    }
}
