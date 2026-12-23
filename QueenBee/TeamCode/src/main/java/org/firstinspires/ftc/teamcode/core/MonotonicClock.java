package org.firstinspires.ftc.teamcode.core;

/** {@code System.nanoTime}: the only wall-clock call allowed in {@code core}. */
public final class MonotonicClock implements Clock, NanoSource {
    public static final MonotonicClock INSTANCE = new MonotonicClock();

    private MonotonicClock() {
    }

    @Override
    public long nowNs() {
        return System.nanoTime();
    }

    @Override
    public long nanos() {
        return System.nanoTime();
    }
}
