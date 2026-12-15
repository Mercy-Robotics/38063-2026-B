package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The per-loop state the hardware IOs of one {@link HardwareParts} share: the loop index and the hardware's own loop time
 * (set by {@link HubIOHardware#beginLoop} at step 2), this loop's paced I2C plan, and the pacing requests the last write
 * phase left (front REV 2m armed and docking, IMU burst, IMU fast heading). Read only by the hardware IOs; nothing here is a logged input
 * (each decision it drives shows up in the Inputs: {@code fresh}, {@code ehProbeThisLoop}, {@code batteryFresh}).
 */
final class HardwareLoop {
    final Clock clock;
    final I2cSchedule schedule = new I2cSchedule();

    /** This loop's index (from {@code Robot} at step 2). */
    long loopIndex = -1;
    /** The hardware's loop time (s), read once at step 2 from {@link #clock}. */
    double tS;

    /** This loop's Control Hub bulk-read stamp (ns): samples from the CH bulk data use it. */
    long chSampleNs;
    /** This loop's Expansion Hub bulk-read stamp (ns). */
    long ehSampleNs;
    /** The CH bulk data is good this loop: CH device getters may run (with no data they would each read the hub). */
    boolean chOk = true;
    /** The EH bulk data is good this loop (false while quarantined or lost). */
    boolean ehOk = true;

    /** The last {@code WallSensorOutputs.frontArmed} sent. */
    boolean frontArmed;
    /** The last {@code WallSensorOutputs.docking} sent. */
    boolean docking;
    /** The last {@code ImuOutputs.burstRequested} sent. */
    boolean imuBurst;
    /** The last {@code ImuOutputs.fastHeading} sent (the IMU slot every 5th loop, LOCALIZATION.md 6.4 and 6.6.6). */
    boolean imuFast;
    /**
     * This loop's match phase (set by {@link MatchIOHardware} at step 3): the IOs whose calls block (the Limelight
     * pipeline switch, the IMU re-initialization) run them only outside RUNNING.
     */
    MatchInputs.Phase phase = MatchInputs.Phase.INIT;

    HardwareLoop(Clock clock) {
        this.clock = clock;
    }

    long nowNs() {
        return clock.nowNs();
    }
}
