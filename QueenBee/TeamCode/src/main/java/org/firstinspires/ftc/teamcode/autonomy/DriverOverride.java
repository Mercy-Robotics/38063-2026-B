package org.firstinspires.ftc.teamcode.autonomy;

/**
 * Who has the drive in the AUTONOMOUS TeleOp mode (AUTONOMY.md 9; lane C): a hard stick push (magnitude over
 * {@code TeleOp.HARD_PUSH} for {@code TeleOp.HARD_PUSH_S}) hands it to the driver at once; sticks idle for
 * {@code Autonomy.RESUME_IDLE_S} hand it back. SKELETON: the rule is here so the tests can pin it; lane C wires it.
 * Pure, allocation-free.
 */
public final class DriverOverride {
    private boolean driver;
    private double pushS;
    private double idleS;

    /**
     * One loop: {@code stick} is the larger stick magnitude (0 to 1), {@code dtS} the loop period. Returns true while the
     * driver has the drive.
     */
    public boolean update(double stick, double dtS, double hardPush, double hardPushS, double resumeIdleS) {
        if (stick >= hardPush) {
            pushS += dtS;
        } else {
            pushS = 0.0;
        }
        if (stick > 0.05) {
            idleS = 0.0;
        } else {
            idleS += dtS;
        }
        if (!driver && pushS >= hardPushS) {
            driver = true;
        } else if (driver && idleS >= resumeIdleS) {
            driver = false;
        }
        return driver;
    }

    public boolean driverHasDrive() {
        return driver;
    }

    public void reset() {
        driver = false;
        pushS = 0.0;
        idleS = 0.0;
    }
}
