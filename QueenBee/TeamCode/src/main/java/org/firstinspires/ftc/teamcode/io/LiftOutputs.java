package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Lift power.
 */
public final class LiftOutputs {
    /** Lift power, -1 to 1. */
    public double power;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(power);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        power = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        power = 0.0;
    }
}
