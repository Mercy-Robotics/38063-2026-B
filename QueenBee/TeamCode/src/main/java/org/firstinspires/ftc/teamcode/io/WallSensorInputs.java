package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Wall range sensors (LOCALIZATION.md 5, 9), one slot per face: the front REV 2m (CH I2C 2, paced and non-blocking,
 * ARCHITECTURE.md 5.5) and the left, right, and rear goBILDA analog lasers (free in the bulk reads). {@code raw} is volts for
 * the analog lasers and mm for the REV 2m.
 */
public final class WallSensorInputs {
    public static final int FRONT = 0;
    public static final int LEFT = 1;
    public static final int RIGHT = 2;
    public static final int REAR = 3;
    public static final int FACES = 4;

    /** Per face: the sensor answered. */
    public final boolean[] connected = new boolean[4];
    /** Per face: a new sample this loop (front: only after a ready status). */
    public final boolean[] fresh = new boolean[4];
    /** Per face: raw reading (V for the analog lasers, mm for the REV 2m). */
    public final double[] raw = new double[4];
    /** Per face: the REV 2m timeout flag (front only). */
    public final boolean[] timedOut = new boolean[4];
    /** Per face: read stamp (ns; latency is subtracted later). */
    public final long[] sampleNs = new long[4];
    /** Measured duration of this loop's front status poll and range read (ns; G13). */
    public long frontReadNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBools(connected, 4);
        r.putBools(fresh, 4);
        r.putDoubles(raw, 4);
        r.putBools(timedOut, 4);
        r.putLongs(sampleNs, 4);
        r.putLong(frontReadNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        r.getBools(connected, 4);
        r.getBools(fresh, 4);
        r.getDoubles(raw, 4);
        r.getBools(timedOut, 4);
        r.getLongs(sampleNs, 4);
        frontReadNs = r.getLong();
    }
}
