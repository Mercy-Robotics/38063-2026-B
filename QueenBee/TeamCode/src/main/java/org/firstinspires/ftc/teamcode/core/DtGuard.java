package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.config.QbTuning;

/**
 * Step 1 of the loop (ARCHITECTURE.md 5.1, championship A1): one clock reading becomes {@code t}, the measured
 * {@code dt}, the capped {@code dt}, and the loop index. The cap is 0.05 s [TUNE]; a gap over 0.15 s [TUNE] is
 * {@code LONG_GAP}: every derivative and filter re-seeds ({@link LoopContext#reseed}) and the capped {@code dt} is 0
 * for that loop. An EH probe loop (up to about 65 ms) is therefore capped, not a gap. Pure; no clock of its own.
 * <p>
 * The Kinetic explicit-step checks of {@code DtGuardTest} (measured, uncapped {@code dt} into mechanism control) wait
 * for the mechanisms (M5).
 */
public final class DtGuard {
    /** The largest {@code dt} limiters and integrators see (s) [TUNE] (home: {@code QbTuning.Loop}). */
    public static final double DT_CAP_S = QbTuning.Loop.DT_CAP_S;
    /** A loop gap over this is LONG_GAP (s) [TUNE] (home: {@code QbTuning.Loop}). */
    public static final double LONG_GAP_S = QbTuning.Loop.LONG_GAP_MS / 1000.0;
    private static final long LONG_GAP_NS = QbTuning.Loop.LONG_GAP_MS * 1_000_000L;

    private static final double S_PER_NS = 1e-9;

    private boolean started;
    private long startNs;
    private long longGaps;
    private long lastNs;

    /** Starts a new OpMode: the next {@link #update} is loop 0. */
    public void reset() {
        started = false;
        longGaps = 0;
    }

    /** Fills {@code ctx} from this loop's one clock reading. */
    public void update(LoopContext ctx, long nowNs) {
        if (!started) {
            started = true;
            startNs = nowNs;
            lastNs = nowNs;
            ctx.nowNs = nowNs;
            ctx.loopIndex = 0;
            ctx.tS = 0.0;
            ctx.lastLoopS = 0.0;
            ctx.dtS = 0.0;
            ctx.dtCappedS = 0.0;
            ctx.longGap = false;
            ctx.reseed = true;
            return;
        }
        double t = (nowNs - startNs) * S_PER_NS;
        ctx.lastLoopS = ctx.tS;
        ctx.tS = t;
        ctx.nowNs = nowNs;
        ctx.loopIndex++;
        long dtNs = nowNs - lastNs;
        lastNs = nowNs;
        if (dtNs < 0L) {
            dtNs = 0L; // a clock that steps back is treated as no time passing
        }
        double dt = dtNs * S_PER_NS;
        ctx.dtS = dt;
        ctx.longGap = dtNs > LONG_GAP_NS; // compared in ns, so exactly 0.15 s is not a gap
        ctx.reseed = ctx.longGap;
        if (ctx.longGap) {
            longGaps++;
            ctx.dtCappedS = 0.0;
        } else {
            ctx.dtCappedS = dt > DT_CAP_S ? DT_CAP_S : dt;
        }
    }

    /** LONG_GAP loops so far in this OpMode. */
    public long longGaps() {
        return longGaps;
    }
}
