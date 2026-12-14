package org.firstinspires.ftc.teamcode.core;

/**
 * A test {@link Clock} and {@link NanoSource}: the loop clock returns {@link #nowNs} and counts reads; the timer source
 * returns {@link #nanos} and then advances it by {@link #nanoStepNs}, so section times are known.
 */
public final class TestClock implements Clock, NanoSource {
    public long nowNs;
    public long nanos;
    public long nanoStepNs;
    public int clockReads;
    public int nanoReads;

    @Override
    public long nowNs() {
        clockReads++;
        return nowNs;
    }

    @Override
    public long nanos() {
        nanoReads++;
        long v = nanos;
        nanos += nanoStepNs;
        return v;
    }

    /** Moves the loop clock on. */
    public void advanceMs(double ms) {
        nowNs += (long) (ms * 1e6);
    }
}
