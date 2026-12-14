package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Gamepad rumble and LED color, per pad.
 */
public final class GamepadOutputs {
    /** Per pad: rumble for this many ms (0 = none this loop). */
    public final int[] rumbleMs = new int[2];
    /** Per pad: LED color as 0xRRGGBB. */
    public final int[] ledRgb = new int[2];

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putInts(rumbleMs, 2);
        r.putInts(ledRgb, 2);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        r.getInts(rumbleMs, 2);
        r.getInts(ledRgb, 2);
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        for (int i = 0; i < rumbleMs.length; i++) {
            rumbleMs[i] = 0;
        }
    }
}
