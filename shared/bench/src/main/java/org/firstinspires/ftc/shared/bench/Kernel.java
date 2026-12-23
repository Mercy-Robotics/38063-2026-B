package org.firstinspires.ftc.shared.bench;

/**
 * A benchmark kernel. {@link #call} is a pure, allocation-free function of {@code i} (K7 excepted); IEEE arithmetic
 * only, so checksums match on every JVM.
 */
public interface Kernel {
    /** {@code K1} ... {@code K7}, or {@code K7grid}. */
    String id();

    /** Allocates every buffer and table once. */
    void setup();

    /** One unit of work; a pure function of {@code i}. */
    long call(int i);

    /** Calls per timed run, sized for about 100 ms on the laptop [est]; the hub uses the same count. */
    int callsPerRun();

    /** Calls before the timed runs (JIT warm-up). */
    int warmupCalls();

    /** The run checksum (see the class comment). */
    long expectedChecksum();
}
