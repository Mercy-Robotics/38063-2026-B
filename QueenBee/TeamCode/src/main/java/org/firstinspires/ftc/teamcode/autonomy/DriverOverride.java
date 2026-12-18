package org.firstinspires.ftc.teamcode.autonomy;

/**
 * Who has the drive in the AUTONOMOUS TeleOp mode (AUTONOMY.md 9): a hard stick push (magnitude at or over
 * {@code TeleOp.HARD_PUSH}) hands the drive to the driver in the same loop; a lighter push held for
 * {@code TeleOp.HARD_PUSH_S} does too (a steady nudge); sticks idle (under {@link #IDLE_STICK}) for
 * {@code Autonomy.RESUME_IDLE_S} hand it back. The rule stops always win over both (the caller cuts the drive before it
 * asks this). Pure, allocation-free.
 */
public final class DriverOverride {
    /** A stick under this counts as idle (the Driver Station's stick noise is about 0.02). */
    public static final double IDLE_STICK = 0.08;

    private boolean driver;
    private double pushS;
    private double idleS;
    private long takeovers;

    /**
     * One loop: {@code stick} is the larger stick magnitude (0 to 1), {@code dtS} the loop period. Returns true while the
     * driver has the drive.
     */
    public boolean update(double stick, double dtS, double hardPush, double hardPushS, double resumeIdleS) {
        double m = stick == stick ? Math.abs(stick) : 0.0;
        double dt = dtS == dtS && dtS > 0.0 ? dtS : 0.0;
        if (m > IDLE_STICK) {
            pushS += dt;
            idleS = 0.0;
        } else {
            pushS = 0.0;
            idleS += dt;
        }
        if (!driver && (m >= hardPush || pushS >= hardPushS)) {
            driver = true;
            takeovers++;
        } else if (driver && idleS >= resumeIdleS) {
            driver = false;
        }
        return driver;
    }

    /** The driver has the drive. */
    public boolean driverHasDrive() {
        return driver;
    }

    /** Take-overs since construction (logs). */
    public long takeovers() {
        return takeovers;
    }

    /** Idle time so far (s). */
    public double idleS() {
        return idleS;
    }

    public void reset() {
        driver = false;
        pushS = 0.0;
        idleS = 0.0;
    }
}
