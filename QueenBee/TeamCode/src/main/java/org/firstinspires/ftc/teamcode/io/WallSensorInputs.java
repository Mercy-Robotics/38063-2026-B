package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Wall range sensors, one slot per face: the paced front REV 2m and three analog lasers. */
public final class WallSensorInputs implements LogFields {
    public static final int FRONT = 0;
    public static final int LEFT = 1;
    public static final int RIGHT = 2;
    public static final int REAR = 3;
    public static final int FACES = 4;

    public final boolean[] connected = new boolean[FACES];
    public final boolean[] fresh = new boolean[FACES]; // a new sample this loop
    public final double[] raw = new double[FACES]; // V for the analog lasers, mm for the REV 2m
    public final boolean[] timedOut = new boolean[FACES]; // front only
    public final long[] sampleNs = new long[FACES]; // read stamp, latency not subtracted
    public long frontReadNs; // duration of this loop's front poll and range read

    @Override
    public void write(LogRecord r) {
        r.putBools(connected, FACES);
        r.putBools(fresh, FACES);
        r.putDoubles(raw, FACES);
        r.putBools(timedOut, FACES);
        r.putLongs(sampleNs, FACES);
        r.putLong(frontReadNs);
    }

    @Override
    public void read(LogRecord r) {
        r.getBools(connected, FACES);
        r.getBools(fresh, FACES);
        r.getDoubles(raw, FACES);
        r.getBools(timedOut, FACES);
        r.getLongs(sampleNs, FACES);
        frontReadNs = r.getLong();
    }
}
