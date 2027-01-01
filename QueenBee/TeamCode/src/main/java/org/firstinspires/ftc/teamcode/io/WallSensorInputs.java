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
    /** An older front reading counts as distance unknown: the sensor is read only near walls and while docking. */
    public static final double FRONT_MAX_AGE_S = 0.25;

    public final boolean[] connected = new boolean[FACES];
    public final boolean[] fresh = new boolean[FACES]; // a new sample this loop
    public final double[] raw = new double[FACES]; // V for the analog lasers, mm for the REV 2m
    public final boolean[] timedOut = new boolean[FACES]; // front only
    public final long[] sampleNs = new long[FACES]; // read stamp, latency not subtracted
    public long frontReadNs; // duration of this loop's front poll and range read

    /** The front range (m), or NaN when unknown: not connected, timed out, no return, or older than the age limit. */
    public double frontM(long nowNs) {
        double mm = raw[FRONT];
        return connected[FRONT] && !timedOut[FRONT] && !frontOld(nowNs) && mm > 0.0 && !Double.isInfinite(mm)
                ? mm / 1000.0 : Double.NaN;
    }

    public boolean frontOld(long nowNs) {
        return nowNs - sampleNs[FRONT] > FRONT_MAX_AGE_S * 1e9;
    }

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
