package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The compute worker's result copied at step 3 (ARCHITECTURE.md 5.2): sequence number and job kind; the payload stays
 * empty until M7.
 */
public final class WorkerInputs {
    /** Result sequence number (0 = none). */
    public long seq;
    /** Job kind id (0 = none). */
    public int jobKind;
    /** Payload entries (always 0 until M7). */
    public int payloadCount;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(seq);
        r.putInt(jobKind);
        r.putInt(payloadCount);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        seq = r.getLong();
        jobKind = r.getInt();
        payloadCount = r.getInt();
    }
}
