package org.firstinspires.ftc.teamcode.core;

/**
 * A separate time source for {@link LoopTimer} (TEST-PLAN.md 14 item 5). Its readings are diagnostics: they are never a
 * decision input and are never read by logic (ARCHITECTURE.md 15). Injected, so tests give known section times.
 * {@link ComputeWorker} also uses one for its job time limits (M4): a worker-side check between chunks, never a loop
 * decision (an over-limit job is reported, and its result still reaches the loop only through the logged
 * {@code WorkerInputs}).
 */
public interface NanoSource {
    /** Nanoseconds on one monotonic base (any origin). */
    long nanos();
}
