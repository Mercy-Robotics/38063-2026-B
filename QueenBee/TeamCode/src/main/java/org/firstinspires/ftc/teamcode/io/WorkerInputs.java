package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The compute worker's result and shot-surface rebuild state. Replay rebuilds the same surface from the logged input
 * block and swaps it on the same loop.
 */
public final class WorkerInputs implements LogFields {
    public long seq; // result sequence number (0 = none)
    public int jobKind; // 0 = none
    public int payloadCount;
    public long surfaceJobSeq; // 0 = none
    public int surfacePiece = -1; // ShotParams.POLLEN or NECTAR; -1 = none
    public long surfaceInputHash; // first 8 bytes of the rebuilt surface's input hash (0 = none)
    public int surfaceContentCrc; // CRC-32 of the rebuilt surface (0 = none)
    public boolean surfaceSwapped; // swapped in at this loop boundary
    public int surfaceRowsDone; // elevation rows done in the running or last rebuild

    @Override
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

    @Override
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
