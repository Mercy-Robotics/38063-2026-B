package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** goBILDA RGB indicator: a PWM position and the pattern id it came from. Allowed in INIT, unlike the mechanisms. */
public final class LedOutputs implements LogFields {
    public double pos; // servo units
    public int pattern; // subsystems/LedPattern id

    @Override
    public void write(LogRecord r) {
        r.putDouble(pos);
        r.putInt(pattern);
    }

    @Override
    public void read(LogRecord r) {
        pos = r.getDouble();
        pattern = r.getInt();
    }
}
