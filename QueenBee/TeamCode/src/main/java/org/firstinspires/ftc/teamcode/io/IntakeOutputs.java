package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Intake roller power.
 */
public final class IntakeOutputs {
    /** Roller power, -1 to 1. */
    public double rollerPower;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(rollerPower);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rollerPower = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        rollerPower = 0.0;
    }
}
