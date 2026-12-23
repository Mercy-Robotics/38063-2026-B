package org.firstinspires.ftc.teamcode.core;

/** The loop's one time source, read exactly once per loop at step 1; logic never reads a clock. */
public interface Clock {
    /** Nanoseconds on one monotonic base; only differences matter. */
    long nowNs();
}
