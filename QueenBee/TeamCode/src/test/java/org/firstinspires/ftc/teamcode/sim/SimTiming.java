package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;

import java.util.SplittableRandom;

/**
 * Loop time in the sim. The sim IOs call {@link #charge} per transaction in program order; the first write adds
 * compute time; the next loop starts at {@code max(start + T, end + spike)}. IDEAL: calls are free, 20 ms period.
 * CHARGED: table costs with jitter and spikes, seeded.
 */
public final class SimTiming {
    /** Timing modes built in. */
    public enum Mode { IDEAL, CHARGED }

    /** IDEAL period, ns. */
    public static final long IDEAL_PERIOD_NS = 20_000_000L;
    static final double JITTER_SIGMA = 0.2;
    static final double COMPUTE_JITTER = 0.2;
    static final double SPIKE_RATE = 0.003;
    static final double SPIKE_MIN_MS = 10.0;
    static final double SPIKE_MAX_MS = 30.0;
    /** The SDK's per-loop floor T [est]. */
    static final long FLOOR_NS = 0L;

    public final Mode mode;
    public final IoCostTable costs;
    private final SimNoise noise;

    private long loopStartNs;
    private long cursorNs;
    private boolean inWritePhase;
    private long loops;
    private long spikes;
    private long lastSpikeNs;
    private long computeNsThisLoop;
    /** Compute per loop, ms (the table's, or an override for the FL-02 mix check). */
    private double computeMs;
    /** The loop floor T, ns (FL-02's when measured, else {@link #FLOOR_NS}). */
    private final long floorNs;
    /** A fixed per-loop overhead added to every loop's end, ns (0 except in {@code LoopPeriodSampler}). */
    private long overheadNs;
    private double periodMs;
    private double periodJitterMs;

    public SimTiming(Mode mode, IoCostTable costs, long seed) {
        this.mode = mode;
        this.costs = costs;
        this.noise = new SimNoise(new SplittableRandom(seed ^ 0x5DEECE66DL));
        this.computeMs = costs.computeMs();
        this.floorNs = costs.floorMeasured() ? (long) (costs.floorMs() * 1e6) : FLOOR_NS;
    }

    /** Overrides main-thread compute per loop, ms; call before the first loop. */
    public SimTiming computeMs(double ms) {
        computeMs = ms;
        return this;
    }

    /** A fixed loop period with an even jitter either side, ms, in place of the table's costs; before the first loop. */
    public SimTiming periodMs(double ms, double jitterMs) {
        periodMs = ms;
        periodJitterMs = jitterMs;
        return this;
    }

    /** Adds a fixed overhead to every loop (no random draw); call before the first loop. */
    public SimTiming overheadMs(double ms) {
        overheadNs = (long) (ms * 1e6);
        return this;
    }

    /** The loop floor T in use, ns. */
    public long floorNs() {
        return floorNs;
    }

    /** Starts a loop at {@code startNs} (the time the robot's clock returns this loop). */
    public void beginLoop(long startNs) {
        loopStartNs = startNs;
        cursorNs = startNs;
        inWritePhase = false;
        loops++;
    }

    /** The time of a transaction of {@code kind}, and moves the cursor on by its cost. */
    public long charge(TxKind kind) {
        long at = cursorNs;
        if (mode == Mode.CHARGED) {
            cursorNs += costNs(kind);
        }
        return at;
    }

    /** Time of one transaction of a fine kind ({@link IoCostTable#FINE_KEYS} index); advances the cursor. */
    public long chargeCost(int fineKind) {
        long at = cursorNs;
        if (mode == Mode.CHARGED) {
            cursorNs += fineCostNs(fineKind);
        }
        return at;
    }

    /** A transaction that times out (an EH call while the link is down): costs {@code timeoutMs} in CHARGED mode. */
    public long chargeTimeout(double timeoutMs) {
        long at = cursorNs;
        if (mode == Mode.CHARGED) {
            cursorNs += (long) (timeoutMs * 1e6);
        }
        return at;
    }

    /** Adds the compute time once per loop, before the first write. */
    public void writePhase() {
        if (inWritePhase) {
            return;
        }
        inWritePhase = true;
        if (mode == Mode.CHARGED) {
            double f = 1.0 + noise.uniform(-COMPUTE_JITTER, COMPUTE_JITTER);
            computeNsThisLoop = (long) (computeMs * f * 1e6);
            cursorNs += computeNsThisLoop;
        } else {
            computeNsThisLoop = 0L;
        }
    }

    /** The current cursor (the time of the next transaction). */
    public long cursorNs() {
        return cursorNs;
    }

    /** The start of the next loop; call once after the loop's last write. */
    public long nextLoopStartNs() {
        writePhase();                      // a loop with no write still spends its compute time
        if (mode == Mode.IDEAL) {
            return loopStartNs + IDEAL_PERIOD_NS;
        }
        if (periodMs > 0.0) {
            double ms = periodMs + noise.uniform(-periodJitterMs, periodJitterMs);
            return Math.max(cursorNs, loopStartNs + (long) (ms * 1e6));
        }
        long end = cursorNs + overheadNs;
        long before = end;
        if (costs.spikesMeasured()) {
            if (noise.chance(costs.spikeRate())) {
                end += (long) (costs.spikeSizeMs(noise.uniform()) * 1e6);
                spikes++;
            }
        } else if (noise.chance(SPIKE_RATE)) {
            end += (long) (noise.uniform(SPIKE_MIN_MS, SPIKE_MAX_MS) * 1e6);
            spikes++;
        }
        lastSpikeNs = end - before;
        return Math.max(loopStartNs + floorNs, end);
    }

    /** Loops begun. */
    public long loops() {
        return loops;
    }

    /** Spikes drawn so far (CHARGED). */
    public long spikes() {
        return spikes;
    }

    /** The random stall the sim added to the last loop, ns (0 without one). */
    public long lastSpikeNs() {
        return lastSpikeNs;
    }

    /** The words the run summary uses for the cost source. */
    public String costWords() {
        return mode == Mode.IDEAL ? "ideal (no costs)" : costs.source;
    }

    /** One transaction's cost, ns. */
    private long costNs(TxKind kind) {
        if (!costs.kindMeasured(kind)) {
            return jittered(costs.costMs(kind));
        }
        int n = costs.mixSize(kind);
        int fine = n == 1 ? costs.mixFine(kind, 0) : costs.pickFine(kind, noise.uniform());
        return fineCostNs(fine);
    }

    private long fineCostNs(int fine) {
        if (costs.fineMeasured(fine)) {
            return (long) (costs.fineSampleMs(fine, noise.uniform()) * 1e6);
        }
        return jittered(costs.fineMiddleMs(fine));
    }

    private long jittered(double medianMs) {
        double z = noise.gaussian();
        return (long) (medianMs * StrictMath.exp(JITTER_SIGMA * z) * 1e6);
    }
}
