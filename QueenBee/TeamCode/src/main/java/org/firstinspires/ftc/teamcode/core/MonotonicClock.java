package org.firstinspires.ftc.teamcode.core;

/**
 * The robot's {@link Clock} and {@link NanoSource}: {@code System.nanoTime}. This is the one wall-clock call allowed in
 * {@code core} (ArchitectureTest {@code wallClockScan}); every other class gets time from the loop clock it is handed.
 */
public final class MonotonicClock implements Clock, NanoSource {
    /** Stateless, so one shared instance is enough. */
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
