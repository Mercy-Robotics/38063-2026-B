package org.firstinspires.ftc.shared.bench;

/**
 * One benchmark kernel (TEST-PLAN.md 8.4 FL-03, M2-PLAN.md 3.2): the same code timed on the hub (FL-03) and on the
 * laptop ({@code BenchKernelsTest}), so the hub factor F = hub ns / laptop ns compares the same work.
 * <p>
 * Contract: {@link #setup()} allocates everything once; {@link #call(int)} is a pure function of {@code i} given the
 * setup state (it resets any working state it uses), allocates nothing (K7 excepted: the pathfinder allocates, and its
 * bytes are reported), and returns a checksum so the JIT cannot drop the work. The checksum of one run is the wrapping
 * sum of {@code call(i)} for {@code i = 0 .. callsPerRun() - 1}; it equals {@link #expectedChecksum()} on every JVM,
 * because the kernels use only IEEE arithmetic, {@code Math.sqrt}, and {@code StrictMath}.
 */
public interface Kernel {
    /** The id ({@code K1} ... {@code K7}, or {@code K7grid} for the pathfinder's grid build). */
    String id();

    /** Allocates every buffer and table once. */
    void setup();

    /** One unit of work; a pure function of {@code i}. */
    long call(int i);

    /** Calls per timed run, sized for about 100 ms on the laptop [est] (G3); the hub uses the same count. */
    int callsPerRun();

    /** Calls before the timed runs (JIT warm-up). */
    int warmupCalls();

    /** The run checksum (see the class comment). */
    long expectedChecksum();
}
