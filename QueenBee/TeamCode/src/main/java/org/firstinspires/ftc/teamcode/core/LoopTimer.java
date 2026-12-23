package org.firstinspires.ftc.teamcode.core;

/**
 * Loop health: per-section times, a 1 ms-bin histogram of the loop period, and overruns with their slowest section and
 * transactions. Diagnostics only, never read by a decision. Allocation-free after construction.
 */
public final class LoopTimer {
    public static final long SOFT_OVERRUN_NS = 20 * 1_000_000L; // VERIFY
    public static final long HARD_OVERRUN_NS = 40 * 1_000_000L; // VERIFY
    /** 1 ms bins; the last bin also holds every longer loop. */
    public static final int BINS = 200;
    /** Loops kept for the medians. */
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

    /** The previous loop's period is the time between two starts. */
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
     * Records this loop's read-to-write time and, if the period that just closed was an overrun, the overrun record.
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

    /** The lower edge of the 1 ms bin holding the percentile; 0 with no samples. */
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

    public boolean lastWasHardOverrun() {
        return lastHard;
    }

    public long lastPeriodNs() {
        return lastPeriodNs;
    }

    public long sectionNs(LoopSection s) {
        return sectionNs[s.ordinal()];
    }

    public LoopSection lastSlowest() {
        return lastSlowest;
    }

    /** Steps 3 to 13 of the last ended loop (ns). */
    public long lastReadToWriteNs() {
        return lastRtwNs;
    }

    /** Median over steps 3 to 13 (s); 0 before the first ended loop. */
    public double readToWriteMedianS() {
        return median(rtwRing, rtwCount) * 1e-9;
    }

    /** Median loop period (s); 0 before the second loop. */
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

    public int overrunTxTotal() {
        return overrunTxTotal;
    }

    public int overrunTxCount() {
        return overrunTxCount;
    }

    public TxKind overrunTxKind(int i) {
        return overrunKinds[i];
    }

    public int overrunTxDevice(int i) {
        return overrunDevices[i];
    }

    private LoopSection slowestSection() {
        int best = 0;
        for (int i = 1; i < sectionNs.length; i++) {
            if (sectionNs[i] > sectionNs[best]) {
                best = i;
            }
        }
        return SECTIONS[best];
    }

    /** The lower middle for an even count; insertion sort, no allocation. */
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
