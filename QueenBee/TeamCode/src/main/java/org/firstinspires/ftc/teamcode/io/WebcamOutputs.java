package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Webcam pipeline enable.
 */
public final class WebcamOutputs {
    /** Run the pipeline. */
    public boolean enabled;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(enabled);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        enabled = r.getBool();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        enabled = false;
    }
}
