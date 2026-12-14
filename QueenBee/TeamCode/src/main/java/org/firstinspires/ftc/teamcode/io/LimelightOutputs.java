package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Limelight pipeline selection. The SDK's switch is a blocking HTTP call (up to a 15 s read timeout), so it is sent only
 * when asked for, only in INIT, paced and capped ({@code LimelightIOHardware}); the M7 worker owns any switch while
 * RUNNING.
 */
public final class LimelightOutputs {
    /** Pipeline index to run; -1 (the default) asks for no change. */
    public int pipeline = -1;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putInt(pipeline);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        pipeline = r.getInt();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
    }
}
