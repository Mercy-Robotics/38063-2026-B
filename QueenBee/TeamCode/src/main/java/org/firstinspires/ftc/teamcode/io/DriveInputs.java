package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Drive motors (ARCHITECTURE.md 6.2): power only. The drive encoders are not wired (a drive port carries the turret
 * Through Bore), so there is nothing to read but health.
 */
public final class DriveInputs {
    /** Every drive motor answered its last write. */
    public boolean connected;
    /** Caught SDK faults on the drive motors since INIT. */
    public int faultCount;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putInt(faultCount);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        connected = r.getBool();
        faultCount = r.getInt();
    }
}
