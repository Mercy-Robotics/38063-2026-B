package org.firstinspires.ftc.teamcode.io;

/**
 * The paced I2C slots, shared by the hardware and sim IOs so both read on the same loops. At most one paced read per loop:
 * the front REV 2m poll keeps its own loops, and a due EH probe, IMU, or battery read (in that order) waits for the next
 * free loop. The IMU burst is outside the rule. Decisions use only the loop index, the loop time, and logged flags, so
 * replay repeats them.
 */
public final class I2cSchedule {
    public static final int FRONT_MOD = 3; // VERIFY
    public static final int FRONT_MOD_DOCKING = 2; // VERIFY
    public static final int BATTERY_MOD = 10; // VERIFY
    public static final int BATTERY_SLOT = 1; // VERIFY
    public static final int IMU_MOD = 25; // VERIFY
    public static final int IMU_SLOT = 2; // VERIFY
    /** With fast heading the IMU is due where index mod this equals {@code IMU_SLOT % IMU_FAST_MOD}. */
    public static final int IMU_FAST_MOD = 5; // VERIFY
    /** Front REV 2m measurement period (s). */
    public static final double FRONT_PERIOD_S = 0.033; // VERIFY

    /** What to read this loop. */
    public boolean frontPoll;
    public boolean battery;
    public boolean imu;
    public boolean imuBurst;
    public boolean ehProbe;

    private boolean batteryDue;
    private boolean imuDue;
    private boolean probeDue;
    private boolean hasRange;
    private double lastRangeS;

    public void reset() {
        batteryDue = false;
        imuDue = false;
        probeDue = false;
        hasRange = false;
        frontPoll = battery = imu = imuBurst = ehProbe = false;
    }

    /** Decides this loop's paced reads. */
    public void plan(long loopIndex, boolean frontArmed, boolean docking, boolean burst, boolean fastHeading,
                     boolean ehProbeWanted) {
        frontPoll = false;
        battery = false;
        imu = false;
        ehProbe = false;
        imuBurst = burst;
        if (loopIndex % BATTERY_MOD == BATTERY_SLOT) {
            batteryDue = true;
        }
        if (loopIndex % IMU_MOD == IMU_SLOT || (fastHeading && loopIndex % IMU_FAST_MOD == IMU_SLOT % IMU_FAST_MOD)) {
            imuDue = true;
        }
        if (burst) {
            imuDue = false; // the burst already reads the IMU this loop
        }
        if (ehProbeWanted) {
            probeDue = true;
        }
        int mod = docking ? FRONT_MOD_DOCKING : FRONT_MOD;
        if (frontArmed && loopIndex % mod == 0) {
            frontPoll = true;
            return;
        }
        if (probeDue) {
            ehProbe = true;
            probeDue = false;
        } else if (imuDue) {
            imu = true;
            imuDue = false;
        } else if (batteryDue) {
            battery = true;
            batteryDue = false;
        }
    }

    /**
     * Call after this loop's front status poll: true when the range read may follow (polled, ready, and at least
     * {@link #FRONT_PERIOD_S} since the last range read).
     */
    public boolean allowRangeRead(boolean ready, double tS) {
        if (!frontPoll || !ready) {
            return false;
        }
        if (hasRange && tS - lastRangeS < FRONT_PERIOD_S) {
            return false;
        }
        hasRange = true;
        lastRangeS = tS;
        return true;
    }
}
