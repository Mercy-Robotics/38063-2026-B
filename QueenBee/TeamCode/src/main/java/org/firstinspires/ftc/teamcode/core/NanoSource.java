package org.firstinspires.ftc.teamcode.core;

/**
 * A separate time source for {@link LoopTimer} only (TEST-PLAN.md 14 item 5). Its readings are diagnostics: they are
 * never a decision input and are never read by logic (ARCHITECTURE.md 15). Injected, so tests give known section times.
 */
public interface NanoSource {
    /** Nanoseconds on one monotonic base (any origin). */
    long nanos();
}
