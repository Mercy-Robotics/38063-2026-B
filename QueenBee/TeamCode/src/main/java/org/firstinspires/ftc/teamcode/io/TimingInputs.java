package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Timing values decisions may use, copied from earlier loops and logged (never read {@code LoopTimer}). */
public final class TimingInputs implements LogFields {
    public double readToWriteS; // median read-to-write time
    public double loopPeriodS; // median loop period

    @Override
    public void write(LogRecord r) {
        r.putDouble(readToWriteS);
        r.putDouble(loopPeriodS);
    }

    @Override
    public void read(LogRecord r) {
        readToWriteS = r.getDouble();
        loopPeriodS = r.getDouble();
    }
}
