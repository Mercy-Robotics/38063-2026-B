package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Driver LED health.
 */
public final class LedInputs {
    /** The LED servo port answered. */
    public boolean connected;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(connected);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        connected = r.getBool();
    }
}
