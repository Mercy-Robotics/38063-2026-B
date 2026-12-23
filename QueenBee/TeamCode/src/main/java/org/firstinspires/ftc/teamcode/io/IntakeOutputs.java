package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Intake roller power, -1 to 1. */
public final class IntakeOutputs implements LogFields {
    public double rollerPower;

    @Override
    public void write(LogRecord r) {
        r.putDouble(rollerPower);
    }

    @Override
    public void read(LogRecord r) {
        rollerPower = r.getDouble();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        rollerPower = 0.0;
    }
}
