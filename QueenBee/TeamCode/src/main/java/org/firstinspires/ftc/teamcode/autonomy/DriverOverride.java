package org.firstinspires.ftc.teamcode.autonomy;

/**
 * Who has the drive in the AUTONOMOUS TeleOp mode: a hard stick push takes it in the same loop, a lighter push after
 * the hold time, and sticks idle for the resume time give it back.
 */
public final class DriverOverride {
    /** A stick under this counts as idle (the Driver Station's stick noise is about 0.02). */
    public static final double IDLE_STICK = 0.08;

    private boolean driver;
    private double pushS;
    private double idleS;
    /** {@code stick}: the larger stick magnitude (0 to 1). Returns true while the driver has the drive. */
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
        } else if (driver && idleS >= resumeIdleS) {
            driver = false;
        }
        return driver;
    }
}
