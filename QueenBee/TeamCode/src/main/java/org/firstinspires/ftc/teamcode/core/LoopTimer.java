package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.config.QbTuning;

/**
 * Loop health (ARCHITECTURE.md 5.7, {@code SIMULATORS.md} 11.4 item 6): per-section times from an injected
 * {@link NanoSource}, a 1 ms-bin histogram of the loop period (p50, p95, p99, max), soft overruns (period over 20 ms)
 * and hard overruns (over 40 ms, the {@code LOOP_OVERRUN} line), each with the slowest section, and the last overrun
 * record with that loop's transaction list.
 * <p>
 * Diagnostics only: never read by a decision. A value a decision needs (the read-to-write median, the loop period) is
 * copied by {@code Robot} into {@code io/TimingInputs} at step 3, logged, and replayed (ARCHITECTURE.md 15, G24).
 * Allocation-free after construction.
 */
public final class LoopTimer {
    /** Soft overrun: a loop period over this (ns; home: {@code QbTuning.Loop}). */
    public static final long SOFT_OVERRUN_NS = QbTuning.Loop.SOFT_OVERRUN_MS * 1_000_000L;
    /** Hard overrun ({@code LOOP_OVERRUN}): a loop period over this (ns; home: {@code QbTuning.Loop}). */
    public static final long HARD_OVERRUN_NS = QbTuning.Loop.HARD_OVERRUN_MS * 1_000_000L;
    /** Histogram bins of 1 ms; the last bin also holds every longer loop. */
    public static final int BINS = 200;
    /** Earlier loops kept for the read-to-write and period medians. */
    public static final int MEDIAN_WINDOW = 25;

    private static final LoopSection[] SECTIONS = LoopSection.values();
    private static final long NS_PER_MS = 1_000_000L;

    private final NanoSource nanos;
    private final long[] sectionStart = new long[SECTIONS.length];
    private final long[] sectionNs = new long[SECTIONS.length];
    private final long[] histogram = new long[BINS];
    private long samples;
    private long maxNs;
    private long loopStartNs;
    private boolean hasLastStart;
    private long lastPeriodNs;
    private long softOverruns;
    private long hardOverruns;
    private LoopSection lastSlowest = LoopSection.CLOCK;
    private boolean lastSoft;
    private boolean lastHard;

    private final long[] rtwRing = new long[MEDIAN_WINDOW];
    private final long[] periodRing = new long[MEDIAN_WINDOW];
    private final long[] scratch = new long[MEDIAN_WINDOW];
    private long lastRtwNs;
    private int rtwCount;
    private int rtwNext;
    private int periodCount;
    private int periodNext;

    private long overrunLoop = -1;
    private long overrunPeriodNs;
    private LoopSection overrunSlowest = LoopSection.CLOCK;
    private final TxKind[] overrunKinds = new TxKind[TxCounter.LIST_CAPACITY];
    private final int[] overrunDevices = new int[TxCounter.LIST_CAPACITY];
    private int overrunTxCount;
    private int overrunTxTotal;

    public LoopTimer(NanoSource nanos) {
        this.nanos = nanos;
    }

    /** Starts a loop: the period of the previous loop is the time between two starts. */
    public void beginLoop() {
        long now = nanos.nanos();
        if (hasLastStart) {
            addPeriod(now - loopStartNs);
        }
        hasLastStart = true;
        loopStartNs = now;
        for (int i = 0; i < sectionNs.length; i++) {
            sectionNs[i] = 0;
        }
    }

    public void begin(LoopSection s) {
        sectionStart[s.ordinal()] = nanos.nanos();
    }

    public void end(LoopSection s) {
        int i = s.ordinal();
        sectionNs[i] += nanos.nanos() - sectionStart[i];
    }

    /**
     * Ends a loop (step 17): records the read-to-write time of this loop and, if the period that just closed was an
     * overrun, the overrun record with this loop's transaction list.
     */
    public void endLoop(long loopIndex, TxCounter tx) {
        long rtw = 0;
        for (int i = LoopSection.READ.ordinal(); i <= LoopSection.WRITE.ordinal(); i++) {
            rtw += sectionNs[i];
        }
        lastRtwNs = rtw;
        rtwRing[rtwNext] = rtw;
        rtwNext = (rtwNext + 1) % MEDIAN_WINDOW;
        if (rtwCount < MEDIAN_WINDOW) {
            rtwCount++;
        }
        lastSlowest = slowestSection();
        if (lastSoft || lastHard) {
            overrunLoop = loopIndex;
            overrunPeriodNs = lastPeriodNs;
            overrunSlowest = lastSlowest;
            overrunTxTotal = tx.txTotal();
            overrunTxCount = tx.txListSize();
            for (int i = 0; i < overrunTxCount; i++) {
                overrunKinds[i] = tx.txListKind(i);
                overrunDevices[i] = tx.txListDevice(i);
            }
        }
    }

    /** Records one loop period directly (tests and the sim's timing plan use it too). */
    public void addPeriod(long periodNs) {
        int bin = (int) Math.min(BINS - 1, Math.max(0, periodNs / NS_PER_MS));
        histogram[bin]++;
        samples++;
        lastPeriodNs = periodNs;
        if (periodNs > maxNs) {
            maxNs = periodNs;
        }
        lastSoft = periodNs > SOFT_OVERRUN_NS;
        lastHard = periodNs > HARD_OVERRUN_NS;
        if (lastSoft) {
            softOverruns++;
        }
        if (lastHard) {
            hardOverruns++;
        }
        periodRing[periodNext] = periodNs;
        periodNext = (periodNext + 1) % MEDIAN_WINDOW;
        if (periodCount < MEDIAN_WINDOW) {
            periodCount++;
        }
    }

    // ------------------------------------------------------------------------------------------------ readers

    /** Period percentile in ms (the lower edge of the 1 ms bin that holds it); 0 with no samples. */
    public int percentileMs(double p) {
        if (samples == 0) {
            return 0;
        }
        long rank = (long) Math.ceil(p * samples);
        if (rank < 1) {
            rank = 1;
        }
        long seen = 0;
        for (int b = 0; b < BINS; b++) {
            seen += histogram[b];
            if (seen >= rank) {
                return b;
            }
        }
        return BINS - 1;
    }

    public int p50Ms() {
        return percentileMs(0.50);
    }

    public int p95Ms() {
        return percentileMs(0.95);
    }

    public int p99Ms() {
        return percentileMs(0.99);
    }

    /** The longest period so far (ns). */
    public long maxNs() {
        return maxNs;
    }

    public long samples() {
        return samples;
    }

    public long softOverruns() {
        return softOverruns;
    }

    public long hardOverruns() {
        return hardOverruns;
    }

    /** True when the period that closed at the last {@link #beginLoop} was over 40 ms. */
    public boolean lastWasHardOverrun() {
        return lastHard;
    }

    /** The last loop period (ns; 0 before the second loop). */
    public long lastPeriodNs() {
        return lastPeriodNs;
    }

    /** Time spent in a section in the current or last loop (ns). */
    public long sectionNs(LoopSection s) {
        return sectionNs[s.ordinal()];
    }

    /** The slowest section of the last ended loop. */
    public LoopSection lastSlowest() {
        return lastSlowest;
    }

    /** The last ended loop's read-to-write time, steps 3 to 13 (ns). */
    public long lastReadToWriteNs() {
        return lastRtwNs;
    }

    /** Median read-to-write time (steps 3 to 13) of earlier loops (s); 0 before the first ended loop. */
    public double readToWriteMedianS() {
        return median(rtwRing, rtwCount) * 1e-9;
    }

    /** Median loop period of earlier loops (s); 0 before the second loop. */
    public double periodMedianS() {
        return median(periodRing, periodCount) * 1e-9;
    }

    /** Loop index of the last overrun record, or -1. */
    public long overrunLoop() {
        return overrunLoop;
    }

    public long overrunPeriodNs() {
        return overrunPeriodNs;
    }

    public LoopSection overrunSlowest() {
        return overrunSlowest;
    }

    /** Transactions of the overrun loop (all kinds). */
    public int overrunTxTotal() {
        return overrunTxTotal;
    }

    /** Entries in the overrun loop's transaction list. */
    public int overrunTxCount() {
        return overrunTxCount;
    }

    public TxKind overrunTxKind(int i) {
        return overrunKinds[i];
    }

    public int overrunTxDevice(int i) {
        return overrunDevices[i];
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private LoopSection slowestSection() {
        int best = 0;
        for (int i = 1; i < sectionNs.length; i++) {
            if (sectionNs[i] > sectionNs[best]) {
                best = i;
            }
        }
        return SECTIONS[best];
    }

    /** Median of the first {@code n} ring entries (the lower middle for an even count); insertion sort, no allocation. */
    private long median(long[] ring, int n) {
        if (n == 0) {
            return 0;
        }
        for (int i = 0; i < n; i++) {
            long v = ring[i];
            int j = i - 1;
            while (j >= 0 && scratch[j] > v) {
                scratch[j + 1] = scratch[j];
                j--;
            }
            scratch[j + 1] = v;
        }
        return scratch[(n - 1) / 2];
    }
}
