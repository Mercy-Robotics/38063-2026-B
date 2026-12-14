package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The loop's time, filled in place once per loop at step 1 by {@link DtGuard} (ARCHITECTURE.md 5.1). Every limiter,
 * integrator, and time-out in the loop reads its time from here, never from a clock.
 */
public final class LoopContext {
    /** The clock reading of this loop (ns, the clock's own base). */
    public long nowNs;
    /** Seconds since the first loop of this OpMode (0 on the first loop). */
    public double tS;
    /** Measured seconds since the last loop (0 on the first loop). Kinetic mechanism control gets this one, uncapped. */
    public double dtS;
    /** {@link #dtS} capped at {@link DtGuard#DT_CAP_S}; what limiters and integrators divide by. 0 on a re-seed loop. */
    public double dtCappedS;
    /** 0 on the first loop of the OpMode, then 1, 2, ... */
    public long loopIndex;
    /** {@link #tS} of the previous loop (0 on the first loop). */
    public double lastLoopS;
    /** True when {@link #dtS} is over {@link DtGuard#LONG_GAP_S} (LONG_GAP). */
    public boolean longGap;
    /** True on the first loop and after a long gap: every derivative and filter re-seeds this loop. */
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
