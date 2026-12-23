package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Turret CR power, -1 to 1; the hardware writes both servos. */
public final class TurretOutputs implements LogFields {
    public double power;

    @Override
    public void write(LogRecord r) {
        r.putDouble(power);
    }

    @Override
    public void read(LogRecord r) {
        power = r.getDouble();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        power = 0.0;
    }
}
