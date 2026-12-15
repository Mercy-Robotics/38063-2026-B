package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.config.QbTuning;

/**
 * The paced I2C slots (ARCHITECTURE.md 5.5; G3), shared by the hardware and sim IOs so both read on the same loops:
 * <ul>
 *   <li>front REV 2m status poll: loop mod 3 = 0 (docking: mod 2), only while armed; a range read follows only when the
 *       status says a new measurement is ready, at most once per measurement period (about 33 ms [VERIFY]); never every
 *       loop;</li>
 *   <li>battery: due on loop mod 10 = 1; hub IMU: due on loop mod 25 = 2, or on loop mod 5 = 2 while the fast heading
 *       slot is on ({@code ImuOutputs.fastHeading}: AUTO running or IMU heading mode, LOCALIZATION.md 6.4 and 6.6.6;
 *       M3 G2); the EH probe: due when {@code LinkWatch} asks (every 0.5 s while quarantined);</li>
 *   <li>no two paced reads in one loop: the front poll keeps its own loops, and a due battery, IMU, or probe read waits
 *       for the next free loop (probe, then IMU, then battery), which also moves them to odd loops while docking;</li>
 *   <li>the IMU burst is outside the rule: read every loop while on, and the routine IMU slot is skipped meanwhile.</li>
 * </ul>
 * Decisions use only the loop index, the loop time, and logged flags, so replay repeats them. Allocation-free.
 */
public final class I2cSchedule {
    /** The slots and the period live in {@code QbTuning.Io} [VERIFY in FL-01]. */
    public static final int FRONT_MOD = QbTuning.Io.FRONT_MOD;
    public static final int FRONT_MOD_DOCKING = QbTuning.Io.FRONT_MOD_DOCKING;
    public static final int BATTERY_MOD = QbTuning.Io.BATTERY_MOD;
    public static final int BATTERY_SLOT = QbTuning.Io.BATTERY_SLOT;
    public static final int IMU_MOD = QbTuning.Io.IMU_MOD;
    public static final int IMU_SLOT = QbTuning.Io.IMU_SLOT;
    /** The fast heading slot: the IMU is due on loops where index mod this equals {@code IMU_SLOT % IMU_FAST_MOD}. */
    public static final int IMU_FAST_MOD = QbTuning.Io.IMU_FAST_MOD;
    /** Front REV 2m measurement period (s) [VERIFY in FL-01]. */
    public static final double FRONT_PERIOD_S = QbTuning.Io.FRONT_PERIOD_S;

    /** This loop: poll the front REV 2m status. */
    public boolean frontPoll;
    /** This loop: read the battery voltage. */
    public boolean battery;
    /** This loop: the routine hub IMU read. */
    public boolean imu;
    /** This loop: the IMU burst read (outside the paced rule). */
    public boolean imuBurst;
    /** This loop: the EH probe (one bulk read while quarantined). */
    public boolean ehProbe;

    private boolean batteryDue;
    private boolean imuDue;
    private boolean probeDue;
    private boolean hasRange;
    private double lastRangeS;
    private long rangeReads;

    /** A new OpMode: nothing due. */
    public void reset() {
        batteryDue = false;
        imuDue = false;
        probeDue = false;
        hasRange = false;
        rangeReads = 0;
        frontPoll = battery = imu = imuBurst = ehProbe = false;
    }

    /** Decides this loop's paced reads with the fast heading slot off (the M1 and M2 form). */
    public void plan(long loopIndex, boolean frontArmed, boolean docking, boolean burst, boolean ehProbeWanted) {
        plan(loopIndex, frontArmed, docking, burst, false, ehProbeWanted);
    }

    /**
     * Decides this loop's paced reads. {@code fastHeading} (last loop's {@code ImuOutputs.fastHeading}) makes the IMU due
     * every {@link #IMU_FAST_MOD}th loop instead of every {@link #IMU_MOD}th; it still waits for a free loop like any
     * paced read, and a burst replaces it.
     */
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
     * Call after this loop's front status poll: true when the range read may follow (a poll this loop, the status says
     * ready, and at least {@link #FRONT_PERIOD_S} since the last range read on the loop clock).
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
        rangeReads++;
        return true;
    }

    /** Paced reads this loop (the burst excluded): 0 or 1. */
    public int pacedThisLoop() {
        return (frontPoll ? 1 : 0) + (battery ? 1 : 0) + (imu ? 1 : 0) + (ehProbe ? 1 : 0);
    }

    public long rangeReads() {
        return rangeReads;
    }
}
