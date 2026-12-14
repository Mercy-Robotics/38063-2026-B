package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Intake roller power and visor position. {@code visorCommanded} false means no visor position is sent.
 */
public final class IntakeOutputs {
    /** Roller power, -1 to 1. */
    public double rollerPower;
    /** Send {@link #visorPos} this loop. */
    public boolean visorCommanded;
    /** Visor servo position (servo units). */
    public double visorPos;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(rollerPower);
        r.putBool(visorCommanded);
        r.putDouble(visorPos);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rollerPower = r.getDouble();
        visorCommanded = r.getBool();
        visorPos = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        rollerPower = 0.0;
        visorCommanded = false;
    }
}
