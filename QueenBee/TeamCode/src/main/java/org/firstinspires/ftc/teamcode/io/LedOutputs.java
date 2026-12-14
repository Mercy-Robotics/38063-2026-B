package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * goBILDA RGB indicator (CH servo 5): a PWM position and the pattern id it came from; sent on change, 5 Hz at most.
 * The LED is the one output allowed in INIT besides zero drive power and slow writes.
 */
public final class LedOutputs {
    /** Indicator PWM position (servo units). */
    public double pos;
    /** Pattern id ({@code subsystems/LedPattern}). */
    public int pattern;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(pos);
        r.putInt(pattern);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        pos = r.getDouble();
        pattern = r.getInt();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
    }
}
