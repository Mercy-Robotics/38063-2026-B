package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Flywheel power and hood position. */
public final class ShooterOutputs implements LogFields {
    public double wheelPower; // -1 to 1
    public boolean hoodCommanded; // false = no hood position is sent (nothing moves in INIT)
    public double hoodPos; // servo units

    @Override
    public void write(LogRecord r) {
        r.putDouble(wheelPower);
        r.putBool(hoodCommanded);
        r.putDouble(hoodPos);
    }

    @Override
    public void read(LogRecord r) {
        wheelPower = r.getDouble();
        hoodCommanded = r.getBool();
        hoodPos = r.getDouble();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        wheelPower = 0.0;
        hoodCommanded = false;
    }
}
