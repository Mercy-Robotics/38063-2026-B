package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Flywheel power and hood position. {@code hoodCommanded} false means no hood position is sent (nothing moves in
 * INIT; the hood comes on in the second START loop).
 */
public final class ShooterOutputs {
    /** Flywheel power, -1 to 1. */
    public double wheelPower;
    /** Send {@link #hoodPos} this loop. */
    public boolean hoodCommanded;
    /** Hood servo position (servo units). */
    public double hoodPos;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(wheelPower);
        r.putBool(hoodCommanded);
        r.putDouble(hoodPos);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        wheelPower = r.getDouble();
        hoodCommanded = r.getBool();
        hoodPos = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        wheelPower = 0.0;
        hoodCommanded = false;
    }
}
