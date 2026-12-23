package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The loop's time, filled by {@link DtGuard} at step 1. Everything in the loop reads its time from here, never from a
 * clock.
 */
public final class LoopContext {
    /** This loop's clock reading (ns). */
    public long nowNs;
    /** Seconds since the first loop of this OpMode. */
    public double tS;
    /** Measured seconds since the last loop, uncapped (Kinetic mechanism control uses this one). */
    public double dtS;
    /** {@link #dtS} capped at {@link DtGuard#DT_CAP_S}, for limiters and integrators. 0 on a re-seed loop. */
    public double dtCappedS;
    public long loopIndex;
    /** {@link #tS} of the previous loop: a time stamp, not a period. */
    public double lastLoopS;
    /** {@link #dtS} is over {@link DtGuard#LONG_GAP_S}. */
    public boolean longGap;
    /** Every derivative and filter re-seeds this loop (the first loop, or after a long gap). */
    public boolean reseed;

    public void write(LogRecord r) {
        r.putLong(nowNs);
        r.putDouble(tS);
        r.putDouble(dtS);
        r.putDouble(dtCappedS);
        r.putLong(loopIndex);
        r.putDouble(lastLoopS);
        r.putBool(longGap);
        r.putBool(reseed);
    }

    public void read(LogRecord r) {
        nowNs = r.getLong();
        tS = r.getDouble();
        dtS = r.getDouble();
        dtCappedS = r.getDouble();
        loopIndex = r.getLong();
        lastLoopS = r.getDouble();
        longGap = r.getBool();
        reseed = r.getBool();
    }
}
