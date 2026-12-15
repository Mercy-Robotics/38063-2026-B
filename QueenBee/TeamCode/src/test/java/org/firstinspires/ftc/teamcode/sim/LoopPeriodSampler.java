package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.shared.bench.MixOp;
import org.firstinspires.ftc.shared.bench.TxMix;
import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;

import java.util.Locale;

/**
 * The loop-period check of ARCHITECTURE.md 19.1 and TEST-PLAN.md 6.2, in its M2 form (M2-PLAN.md G5): it produces
 * nothing; it charges FL-02's own synthetic mix ({@link TxMix}, the loop the hub ran) through {@link SimTiming} in
 * CHARGED mode (fine kinds at their {@link IoCostTable} costs, compute 0, FL-02's own loop body as a fixed additive
 * overhead per loop ({@link IoCostTable#loopOverheadMs()}: the EMPTY p50 of the same variant as the QUIET histogram),
 * the measured loop floor T and spike process) for {@value #LOOPS} loops, and compares the p50 and p95 of the loop periods with FL-02's histogram in
 * {@code data/fieldlab.json}: QUIET is hard, BUSY is reported only (the Limelight poller and worker contention are not
 * in the mix). Either QUIET percentile more than 20% [est] off flags a <b>stale cost table</b>. With no histogram (the
 * empty file) it reports "no histogram [est]" and passes. No Queen Bee code runs on the StarterBot's hub, so only a
 * matching loop can test the cost table.
 */
public final class LoopPeriodSampler {
    /** Loops charged per mix. */
    public static final int LOOPS = 30_000;
    /** A QUIET p50 or p95 this far off flags a stale cost table [est]. */
    public static final double STALE_FRACTION = 0.20;
    /** The check's seed (the team number). */
    public static final long SEED = 38063L;
    public static final TxMix QUIET = TxMix.QUIET;
    public static final TxMix BUSY = TxMix.BUSY;

    /** The {@link IoCostTable} fine kind of each {@link MixOp}. */
    private static final int[] FINE_OF = new int[MixOp.values().length];

    static {
        for (MixOp op : MixOp.values()) {
            int f = IoCostTable.fineIndex(op.costKey);
            if (f < 0) {
                throw new IllegalStateException("MixOp " + op + " has no txCostsMs key in IoCostTable: " + op.costKey);
            }
            FINE_OF[op.ordinal()] = f;
        }
    }

    private LoopPeriodSampler() {
    }

    /** The fine kind {@link SimTiming#chargeCost} charges for an op. */
    public static int fineKind(MixOp op) {
        return FINE_OF[op.ordinal()];
    }

    /** One check. */
    public static final class Result {
        /** True when FL-02's QUIET histogram exists (then the check is hard). */
        public final boolean histogram;
        /** True when a QUIET percentile is more than 20% off. */
        public final boolean stale;
        public final Distribution simQuiet;
        public final Distribution simBusy;
        public final Distribution hubQuiet;
        public final Distribution hubBusy;
        /** (sim - hub) / hub, QUIET p50 and p95; NaN without a histogram. */
        public final double p50Off;
        public final double p95Off;
        public final String report;

        Result(IoCostTable t, Distribution simQuiet, Distribution simBusy) {
            this.simQuiet = simQuiet;
            this.simBusy = simBusy;
            this.hubQuiet = t.quietPeriods();
            this.hubBusy = t.busyPeriods();
            this.histogram = hubQuiet != null;
            this.p50Off = histogram ? off(simQuiet.p50, hubQuiet.p50) : Double.NaN;
            this.p95Off = histogram ? off(simQuiet.p95, hubQuiet.p95) : Double.NaN;
            this.stale = histogram && (Math.abs(p50Off) > STALE_FRACTION || Math.abs(p95Off) > STALE_FRACTION);
            StringBuilder b = new StringBuilder("LOOP-PERIOD-SAMPLER ");
            b.append(String.format(Locale.ROOT, "QUIET sim p50 %.1f ms p95 %.1f ms", simQuiet.p50, simQuiet.p95));
            if (!histogram) {
                b.append("; no histogram [est] (report only)");
            } else {
                b.append(String.format(Locale.ROOT, "; hub (%s) p50 %.1f ms p95 %.1f ms; off %+.0f%% and %+.0f%%",
                        t.quietVariant(), hubQuiet.p50, hubQuiet.p95, 100 * p50Off, 100 * p95Off));
                b.append(stale ? "; stale cost table (over " + Math.round(100 * STALE_FRACTION) + "% [est])"
                        : "; within " + Math.round(100 * STALE_FRACTION) + "%");
            }
            b.append(String.format(Locale.ROOT, "; BUSY (report only) sim p50 %.1f ms p95 %.1f ms", simBusy.p50,
                    simBusy.p95));
            if (hubBusy != null) {
                b.append(String.format(Locale.ROOT, ", hub p50 %.1f ms p95 %.1f ms", hubBusy.p50, hubBusy.p95));
            }
            b.append("; costs: ").append(t.source).append("; floor T ").append(t.floorMs()).append(" ms");
            b.append(String.format(Locale.ROOT, "; loop overhead %.1f ms (%s)", t.loopOverheadMs(),
                    t.loopOverheadSource()));
            this.report = b.toString();
        }

        /** False only when the check is hard and the table is stale. */
        public boolean passed() {
            return !(histogram && stale);
        }
    }

    /** Checks a table with the default seed and loop count. */
    public static Result check(IoCostTable t) {
        return check(t, SEED, LOOPS);
    }

    public static Result check(IoCostTable t, long seed, int loops) {
        return new Result(t, simulate(t, QUIET, seed, loops), simulate(t, BUSY, seed + 1, loops));
    }

    /**
     * The loop-period distribution of {@code loops} loops of {@code mix} charged at {@code t}'s costs (1 ms bins, 200,
     * as {@code LoopTimer} and FL-02).
     */
    public static Distribution simulate(IoCostTable t, TxMix mix, long seed, int loops) {
        SimTiming timing = new SimTiming(SimTiming.Mode.CHARGED, t, seed).computeMs(0.0)
                .overheadMs(t.loopOverheadMs());
        MixOp[] ops = new MixOp[TxMix.MAX_OPS];
        double[] periodMs = new double[loops];
        long start = 0;
        for (int i = 0; i < loops; i++) {
            timing.beginLoop(start);
            int n = mix.ops(i, ops);
            for (int j = 0; j < n; j++) {
                timing.chargeCost(FINE_OF[ops[j].ordinal()]);
            }
            long next = timing.nextLoopStartNs();
            periodMs[i] = (next - start) * 1e-6;
            start = next;
        }
        return Distribution.fromSamples(periodMs, FieldLabKeys.LOOP_BIN_MS, FieldLabKeys.LOOP_BINS);
    }

    private static double off(double sim, double hub) {
        return hub > 0 ? (sim - hub) / hub : Double.POSITIVE_INFINITY;
    }
}
