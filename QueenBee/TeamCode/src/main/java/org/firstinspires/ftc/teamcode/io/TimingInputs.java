package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Timing values decisions may use, copied at step 3 from earlier loops and logged (ARCHITECTURE.md 5.1, 15): never
 * {@code LoopTimer} itself.
 */
public final class TimingInputs {
    /** Median read-to-write time of earlier loops (s); the solver predicts release with it. */
    public double readToWriteS;
    /** Median loop period of earlier loops (s). */
    public double loopPeriodS;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putDouble(readToWriteS);
        r.putDouble(loopPeriodS);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        readToWriteS = r.getDouble();
        loopPeriodS = r.getDouble();
    }
}
