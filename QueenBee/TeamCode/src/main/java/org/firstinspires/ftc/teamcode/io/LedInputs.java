package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Driver LED health. */
public final class LedInputs implements LogFields {
    public boolean connected;

    @Override
    public void write(LogRecord r) {
        r.putBool(connected);
    }

    @Override
    public void read(LogRecord r) {
        connected = r.getBool();
    }
}
