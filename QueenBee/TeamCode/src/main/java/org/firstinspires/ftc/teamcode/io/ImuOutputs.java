package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Hub IMU requests: a burst (every loop while on, outside the paced rule) and a re-initialize (once every 2 s at most,
 * in the paced slot; LOCALIZATION.md 6.4).
 */
public final class ImuOutputs {
    /** Read every loop while true (TiltWatch, M3). */
    public boolean burstRequested;
    /** Re-initialize the IMU in its next slot. */
    public boolean requestReinit;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(burstRequested);
        r.putBool(requestReinit);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        burstRequested = r.getBool();
        requestReinit = r.getBool();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        burstRequested = false;
        requestReinit = false;
    }
}
