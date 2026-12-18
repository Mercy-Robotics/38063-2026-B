package org.firstinspires.ftc.teamcode.nav.avoid;

/**
 * The avoidance filter's answer for one loop (AUTONOMY.md 8): the filtered field velocity command, the speed scale it
 * applied, and why. Preallocated. Contract file: only the integrator changes it.
 */
public final class AvoidResult {
    public static final int CLEAR = 0;
    public static final int SLOW_NEAR_ROBOT = 1;
    public static final int STOP_TIME_TO_CONTACT = 2;
    public static final int HIVE_SLIDE = 3;
    public static final int YIELD = 4;
    public static final int PUSH_LIMIT = 5;
    public static final int PIN_BACKOFF = 6;
    public static final int LOST_TRUST = 7;

    /** Filtered field velocity (m/s, m/s, rad/s). */
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    /** Speed scale applied, 0 to 1. */
    public double scale = 1.0;
    /** The strongest rule that acted ({@link #CLEAR} when none). */
    public int reason = CLEAR;
    /** The robot track that caused it (-1 = none). */
    public int track = -1;
    /** Time to contact with that track (s; infinite when none). */
    public double timeToContactS = Double.POSITIVE_INFINITY;
    /** Ask the path layer for a re-path (blocked lane, yield timeout, push limit). */
    public boolean repath;

    public void clear() {
        vxMps = 0.0;
        vyMps = 0.0;
        omegaRadPerS = 0.0;
        scale = 1.0;
        reason = CLEAR;
        track = -1;
        timeToContactS = Double.POSITIVE_INFINITY;
        repath = false;
    }
}
