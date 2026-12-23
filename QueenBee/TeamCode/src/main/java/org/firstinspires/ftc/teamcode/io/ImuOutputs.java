package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Hub IMU requests: a burst (every loop while on, outside the paced rule), the fast heading slot (the paced IMU read
 * every 5th loop instead of every 25th, while AUTO runs and in IMU heading mode),
 * and a re-initialize (once every 2 s at most, in the paced slot).
 */
public final class ImuOutputs {
    /** Read every loop while true. */
    public boolean burstRequested;
    /** Re-initialize the IMU in its next slot. */
    public boolean requestReinit;
    /** The paced IMU slot every 5th loop (HeadingCheck, : AUTO running or IMU heading mode). */
    public boolean fastHeading;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(burstRequested);
        r.putBool(requestReinit);
        r.putBool(fastHeading);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        burstRequested = r.getBool();
        requestReinit = r.getBool();
        fastHeading = r.getBool();
    }

    /** Copies every field from {@code o} (step 9 puts step 5's requests back after the safe defaults). */
    public void copyFrom(ImuOutputs o) {
        burstRequested = o.burstRequested;
        requestReinit = o.requestReinit;
        fastHeading = o.fastHeading;
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        burstRequested = false;
        requestReinit = false;
        fastHeading = false;
    }
}
