package org.firstinspires.ftc.teamcode.core;

/**
 * The loop clock returns {@link #nowNs} and counts reads; the timer source returns {@link #nanos} and then advances it
 * by {@link #nanoStepNs}.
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

    public void advanceMs(double ms) {
        nowNs += (long) (ms * 1e6);
    }
}
