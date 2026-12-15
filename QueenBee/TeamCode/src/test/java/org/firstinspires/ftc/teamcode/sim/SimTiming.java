package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;

import java.util.SplittableRandom;

/**
 * The robot loop's time in the sim (ARCHITECTURE.md 19.1, TEST-PLAN.md 6.2; G16: IDEAL and CHARGED in M1, TRACE and
 * STRESS later).
 *
 * <p>Lockstep by program order: the sim IOs call {@link #charge} for each transaction as the real code makes it. The
 * call returns the transaction's own time (a read samples the plant there, a write lands there) and moves the loop's
 * cursor on by the transaction's cost. The first write of a loop first adds the compute time ({@link #writePhase}),
 * so every write lands after the reads and the decisions. The next loop starts at
 * {@code max(start + T, end + spike)}.
 *
 * <ul>
 * <li>{@link Mode#IDEAL}: every call is free and the period is a fixed 20 ms (logic tests that must not depend on
 * timing).</li>
 * <li>{@link Mode#CHARGED}: the {@link IoCostTable} cost of each call, compute with +/-20% uniform jitter, a spike
 * process (garbage collection, system pauses), and the SDK's loop floor T. A kind with no FieldLab cost (M2: every
 * kind while {@code data/fieldlab.json} is empty) costs its ARCHITECTURE.md 5.7 middle-case median with log-normal
 * jitter (sigma 0.2), drawn with exactly M1's random-number use, so the estimate path repeats M1 bit for bit. A kind
 * with FieldLab costs (FL-01) picks one of its fine kinds by the {@link IoCostTable} mixture and draws that fine kind's
 * cost from its measured {@code Distribution}. The spike process and T are FL-02's when measured, else a 10 to 30 ms
 * spike on 0.3% of loops and T = 0 [est].</li>
 * </ul>
 * Both are seeded or fixed, so a seed repeats bit for bit ({@code TimingModesTest}).
 */
public final class SimTiming {
    /** Timing modes built in M1. */
    public enum Mode { IDEAL, CHARGED }

    /** IDEAL period, ns. */
    public static final long IDEAL_PERIOD_NS = 20_000_000L;
    static final double JITTER_SIGMA = 0.2;
    static final double COMPUTE_JITTER = 0.2;
    static final double SPIKE_RATE = 0.003;
    static final double SPIKE_MIN_MS = 10.0;
    static final double SPIKE_MAX_MS = 30.0;
    /** The SDK's own per-loop floor T (FieldLab measures it; 0 until then: Queen Bee's loop has no sleep) [est]. */
    static final long FLOOR_NS = 0L;

    public final Mode mode;
    public final IoCostTable costs;
    private final SimNoise noise;

    private long loopStartNs;
    private long cursorNs;
    private boolean inWritePhase;
    private long loops;
    private long spikes;
    private long computeNsThisLoop;
    /** Compute per loop, ms (the table's, or an override for the FL-02 mix check). */
    private double computeMs;
    /** The loop floor T, ns (FL-02's when measured, else {@link #FLOOR_NS}). */
    private final long floorNs;
    /** A fixed per-loop overhead added to every loop's end, ns (0 except in {@code LoopPeriodSampler}). */
    private long overheadNs;

    public SimTiming(Mode mode, IoCostTable costs, long seed) {
        this.mode = mode;
        this.costs = costs;
        this.noise = new SimNoise(new SplittableRandom(seed ^ 0x5DEECE66DL));
        this.computeMs = costs.computeMs();
        this.floorNs = costs.floorMeasured() ? (long) (costs.floorMs() * 1e6) : FLOOR_NS;
    }

    /**
     * Overrides the main-thread compute per loop, ms ({@code LoopPeriodSampler} charges FL-02's synthetic mix with
     * compute 0: that loop does no robot work). Call before the first loop.
     */
    public SimTiming computeMs(double ms) {
        computeMs = ms;
        return this;
    }

    /**
     * Adds a fixed per-loop overhead, ms, to every loop's end (no random draw, so a run without it repeats bit for
     * bit). {@code LoopPeriodSampler} charges FL-02's own loop body this way: the hub's QUIET periods hold it on top of
     * the mix's ops, so it is additive, not a floor (M2 review M1). Call before the first loop.
     */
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

    /**
     * The time of one transaction of a fine kind ({@link IoCostTable#FINE_KEYS} index, the {@code txCostsMs} keys), and
     * moves the cursor on by its cost: the measured draw when FieldLab measured it, else its middle-case median with
     * log-normal jitter. {@code LoopPeriodSampler} charges FL-02's mixes this way.
     */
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

    /** Enters the write phase once per loop: the compute time of steps 4 to 12 is added before the first write. */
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
        long end = cursorNs + overheadNs;
        if (costs.spikesMeasured()) {
            if (noise.chance(costs.spikeRate())) {
                end += (long) (costs.spikeSizeMs(noise.uniform()) * 1e6);
                spikes++;
            }
        } else if (noise.chance(SPIKE_RATE)) {
            end += (long) (noise.uniform(SPIKE_MIN_MS, SPIKE_MAX_MS) * 1e6);
            spikes++;
        }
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

    /** The words the run summary uses for the cost source. */
    public String costWords() {
        return mode == Mode.IDEAL ? "ideal (no costs)" : costs.source;
    }

    /** One transaction's cost, ns. An unmeasured kind takes M1's single log-normal draw (G12: same random use). */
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
