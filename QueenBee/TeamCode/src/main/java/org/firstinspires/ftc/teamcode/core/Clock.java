package org.firstinspires.ftc.teamcode.core;

/**
 * The one time source of the loop (ARCHITECTURE.md 5.1, 15). {@code Robot} reads it exactly once per loop, at step 1;
 * logic never reads a clock. The robot passes {@link MonotonicClock}; the sim and replay pass their own clock (the sim
 * time, or the logged time), so a replayed loop sees the same numbers.
 */
public interface Clock {
    /** Nanoseconds on one monotonic base (any origin; only differences matter). */
    long nowNs();
}
