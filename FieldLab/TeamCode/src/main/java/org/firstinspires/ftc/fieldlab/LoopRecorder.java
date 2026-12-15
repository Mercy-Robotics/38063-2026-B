package org.firstinspires.ftc.fieldlab;

import org.firstinspires.ftc.shared.fieldmath.CsvTable;

/**
 * FL-02's per-loop row (M2-PLAN.md 3.4): {@code mix,variant,loop,tNs,periodNs,gcCountDelta,gcBlockMsDelta,workerNs,
 * pathNs}. One call per loop, at the loop's start; allocation-free except the two ART counter reads (the same in every
 * mix, so the mixes compare). {@code tNs} is from the first recorded loop; {@code periodNs} is from the previous loop's
 * start (0 on the first).
 */
final class LoopRecorder {
    private final CsvTable.Writer rows;
    private final String mix;
    private final String variant;
    private long loop;
    private long firstNs;
    private long lastNs;
    private long lastGcCount = -1L;
    private long lastGcMs = -1L;

    LoopRecorder(CsvTable.Writer rows, String mix, String variant) {
        this.rows = rows;
        this.mix = mix;
        this.variant = variant;
    }

    /** Records one loop that started at nowNs; workerNs and pathNs are the side work finished since the last loop. */
    void record(long nowNs, long workerNs, long pathNs) {
        long gcCount = ThreadFacts.gcStat(ThreadFacts.GC_COUNT);
        long gcMs = ThreadFacts.gcStat(ThreadFacts.GC_BLOCKING_TIME_MS);
        if (loop == 0) {
            firstNs = nowNs;
            lastNs = nowNs;
        }
        if (rows.row() >= 0) {
            rows.set(0, mix).set(1, variant).set(2, loop).set(3, nowNs - firstNs).set(4, loop == 0 ? 0L : nowNs - lastNs)
                    .set(5, delta(gcCount, lastGcCount)).set(6, delta(gcMs, lastGcMs)).set(7, workerNs).set(8, pathNs);
        }
        lastGcCount = gcCount;
        lastGcMs = gcMs;
        lastNs = nowNs;
        loop++;
    }

    private static long delta(long now, long before) {
        return now < 0 || before < 0 ? 0L : now - before;
    }

    long loops() {
        return loop;
    }

    /** Seconds since the first recorded loop. */
    double elapsedS(long nowNs) {
        return loop == 0 ? 0.0 : (nowNs - firstNs) / 1e9;
    }
}
