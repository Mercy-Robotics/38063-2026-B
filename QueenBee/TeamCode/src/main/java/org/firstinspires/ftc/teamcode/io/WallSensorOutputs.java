package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Front REV 2m pacing (ARCHITECTURE.md 5.5): armed only near a wall or FLOWER; docking moves it to every 2nd loop.
 */
public final class WallSensorOutputs {
    /** Poll the front REV 2m in its slot. */
    public boolean frontArmed;
    /** Docking: the front slot is loop mod 2 instead of mod 3. */
    public boolean docking;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(frontArmed);
        r.putBool(docking);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        frontArmed = r.getBool();
        docking = r.getBool();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        frontArmed = false;
        docking = false;
    }
}
