package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The compute worker's result copied at step 3 (ARCHITECTURE.md 5.2): sequence number and job kind; the payload stays
 * empty until M7. M4 adds the shot-surface rebuild state (SHOT-PHYSICS.md 8.2, 13): which job and piece, the new
 * surface's identity (input-hash prefix and content CRC), whether it was swapped in at this loop boundary, and the rows
 * done, so replay rebuilds the same surface from the logged input block and swaps it on the same loop.
 */
public final class WorkerInputs {
    /** Result sequence number (0 = none). */
    public long seq;
    /** Job kind id (0 = none). */
    public int jobKind;
    /** Payload entries (always 0 until M7). */
    public int payloadCount;
    /** Shot-surface rebuild job sequence number (0 = none). */
    public long surfaceJobSeq;
    /** Its piece: {@code ShotParams.POLLEN}, {@code ShotParams.NECTAR}, or -1 (none). */
    public int surfacePiece = -1;
    /** The first 8 bytes of the rebuilt surface's input hash (0 = none). */
    public long surfaceInputHash;
    /** The rebuilt surface's content CRC-32 (0 = none). */
    public int surfaceContentCrc;
    /** The rebuilt surface was swapped in at this loop boundary. */
    public boolean surfaceSwapped;
    /** Elevation rows done in the running (or last) rebuild. */
    public int surfaceRowsDone;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(seq);
        r.putInt(jobKind);
        r.putInt(payloadCount);
        r.putLong(surfaceJobSeq);
        r.putInt(surfacePiece);
        r.putLong(surfaceInputHash);
        r.putInt(surfaceContentCrc);
        r.putBool(surfaceSwapped);
        r.putInt(surfaceRowsDone);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        seq = r.getLong();
        jobKind = r.getInt();
        payloadCount = r.getInt();
        surfaceJobSeq = r.getLong();
        surfacePiece = r.getInt();
        surfaceInputHash = r.getLong();
        surfaceContentCrc = r.getInt();
        surfaceSwapped = r.getBool();
        surfaceRowsDone = r.getInt();
    }
}
