package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.teamcode.core.TxKind;

import java.io.File;

/**
 * The hub cost table (ARCHITECTURE.md 19.1 item 5): per-transaction costs and the main-thread compute time that
 * {@link SimTiming} charges in CHARGED mode, read from {@code data/fieldlab.json} (FieldLab FL-01 and FL-02, M2-PLAN.md
 * 3.3 and 6).
 *
 * <p><b>Fine kinds</b> are the {@code txCostsMs} keys ({@link #FINE_KEYS}). The sim charges by {@link TxKind}, so each
 * kind is a fixed mixture of fine kinds (M2-PLAN.md G4) [est]: BULK = {@code bulkCH} and {@code bulkEH} half and half;
 * WRITE = {@code writeMotorCH}, {@code writeMotorEH}, {@code writeServo}, {@code writeCrServo} equal weights;
 * I2C_READ = {@code i2cPinpoint}, {@code i2cImu}, {@code i2cColorV3}, {@code batteryRead} equal weights;
 * I2C_STATUS_POLL = {@code i2cRev2mStatus}; I2C_RANGE_READ = {@code i2cRev2mRange}; SLOW_WRITE = {@code modeChange};
 * EH_PROBE = {@code bulkEH}; CURRENT_READ = {@code currentRead}. A fine kind with no measured distribution keeps its
 * middle-case value.
 *
 * <p>While {@code values} is empty (M2-desktop) the ARCHITECTURE.md 5.7 <b>middle case</b> is used (bulk 2.5 ms, I2C
 * 3.0 ms, write 1.0 ms) and every run summary says "estimated costs". {@link #source} says "partly measured costs (k of
 * 8 kinds)" when only some kinds have every fine cost measured, and "measured costs (FieldLab FL-01 date)" when all do.
 * The loop floor T and the spike process come from {@code loopPeriodMs} when it is present (FL-02). The QUIET and EMPTY
 * histograms the loop-period check uses come from one variant ({@link #loopVariant()}: {@code competition} when FL-02
 * ran it, else {@code laptop}), the same one the analyzer takes the floor and the spikes from.
 */
public final class IoCostTable {
    /** Middle case, ms (ARCHITECTURE.md 5.7) [est, MEASURE in FieldLab FL-01]. */
    static final double BULK_MS = 2.5;
    static final double I2C_MS = 3.0;
    static final double WRITE_MS = 1.0;
    static final double SLOW_WRITE_MS = 6.0;     // mode, PIDF, direction: 4 to 8 ms (ARCHITECTURE.md 5.6)
    /** Compute on the main thread, match build (ARCHITECTURE.md 5.7 total) [est]. */
    static final double COMPUTE_MS = 3.6;
    /** The EH call timeout before FL-01 measures it, ms [est] (the {@link HubLinkPlant} default). */
    static final double EH_TIMEOUT_MS = 100.0;

    /** The fine kinds: the {@code txCostsMs} cost keys ({@code FieldLabKeys.Tx}), in this order. */
    public static final String[] FINE_KEYS = {
            FieldLabKeys.Tx.BULK_CH, FieldLabKeys.Tx.BULK_EH, FieldLabKeys.Tx.I2C_PINPOINT, FieldLabKeys.Tx.I2C_IMU,
            FieldLabKeys.Tx.I2C_COLOR_V3, FieldLabKeys.Tx.I2C_REV2M_STATUS, FieldLabKeys.Tx.I2C_REV2M_RANGE,
            FieldLabKeys.Tx.WRITE_MOTOR_CH, FieldLabKeys.Tx.WRITE_MOTOR_EH, FieldLabKeys.Tx.WRITE_SERVO,
            FieldLabKeys.Tx.WRITE_CR_SERVO, FieldLabKeys.Tx.MODE_CHANGE, FieldLabKeys.Tx.BATTERY_READ,
            FieldLabKeys.Tx.CURRENT_READ};
    public static final int BULK_CH = 0;
    public static final int BULK_EH = 1;
    public static final int I2C_PINPOINT = 2;
    public static final int I2C_IMU = 3;
    public static final int I2C_COLOR_V3 = 4;
    public static final int I2C_REV2M_STATUS = 5;
    public static final int I2C_REV2M_RANGE = 6;
    public static final int WRITE_MOTOR_CH = 7;
    public static final int WRITE_MOTOR_EH = 8;
    public static final int WRITE_SERVO = 9;
    public static final int WRITE_CR_SERVO = 10;
    public static final int MODE_CHANGE = 11;
    public static final int BATTERY_READ = 12;
    public static final int CURRENT_READ = 13;
    public static final int FINE_COUNT = FINE_KEYS.length;

    /** The fixed mixture per {@link TxKind} (M2-PLAN.md G4), equal weights inside a kind [est]. */
    private static final int[][] MIX = new int[TxKind.values().length][];

    static {
        MIX[TxKind.BULK.ordinal()] = new int[]{BULK_CH, BULK_EH};
        MIX[TxKind.WRITE.ordinal()] = new int[]{WRITE_MOTOR_CH, WRITE_MOTOR_EH, WRITE_SERVO, WRITE_CR_SERVO};
        MIX[TxKind.I2C_READ.ordinal()] = new int[]{I2C_PINPOINT, I2C_IMU, I2C_COLOR_V3, BATTERY_READ};
        MIX[TxKind.I2C_STATUS_POLL.ordinal()] = new int[]{I2C_REV2M_STATUS};
        MIX[TxKind.I2C_RANGE_READ.ordinal()] = new int[]{I2C_REV2M_RANGE};
        MIX[TxKind.SLOW_WRITE.ordinal()] = new int[]{MODE_CHANGE};
        MIX[TxKind.EH_PROBE.ordinal()] = new int[]{BULK_EH};
        MIX[TxKind.CURRENT_READ.ordinal()] = new int[]{CURRENT_READ};
    }

    /** One-sided 95% point of a standard normal: the p95 of the log-normal estimate is median x exp(1.645 sigma). */
    static final double Z95 = 1.6448536269514722;

    private final double[] costMs = new double[TxKind.values().length];
    private final Distribution[] fine = new Distribution[FINE_COUNT];
    private final boolean[] kindDrawn = new boolean[TxKind.values().length];
    private final boolean[] kindFull = new boolean[TxKind.values().length];
    private final int kindsMeasured;
    /** True when every kind's costs came from FieldLab; false = estimated (all or part). */
    public final boolean measured;
    /** True when some fine costs are measured but not every kind has all of its fine costs measured. */
    public final boolean partly;
    /** Where the table came from, for the run summary. */
    public final String source;
    /** Where the loop floor and spike process came from ("no histogram [est]" before FL-02). */
    public final String loopSource;

    private final double ehTimeoutMs;
    private final boolean ehTimeoutMeasured;
    private final double floorMs;
    private final boolean floorMeasured;
    private final double spikeRate;
    private final Distribution spikeSize;
    private final double spikeSizeConstMs;
    private final boolean spikesMeasured;
    private final Distribution quiet;
    private final Distribution busy;
    private final Distribution empty;
    private final String quietVariant;

    private IoCostTable(String estimateSource, FieldLabData data) {
        FieldLabData.Section tx = data == null ? null : data.section(FieldLabKeys.TX_COSTS);
        FieldLabData.Section loop = data == null ? null : data.section(FieldLabKeys.LOOP_PERIOD);
        boolean any = false;
        for (int f = 0; f < FINE_COUNT; f++) {
            Distribution d = tx == null ? null : tx.dist(FINE_KEYS[f]);
            if (d != null && d.isValid()) {
                fine[f] = d;
                any = true;
            }
        }
        int full = 0;
        for (TxKind k : TxKind.values()) {
            int[] mix = MIX[k.ordinal()];
            boolean all = true;
            boolean some = false;
            double sum = 0;
            for (int f : mix) {
                all &= fine[f] != null;
                some |= fine[f] != null;
                sum += fineMedianMs(f);
            }
            kindDrawn[k.ordinal()] = some;
            kindFull[k.ordinal()] = all;
            full += all ? 1 : 0;
            costMs[k.ordinal()] = some ? sum / mix.length : middleMs(k);
        }
        kindsMeasured = full;
        measured = full == TxKind.values().length;
        partly = any && !measured;
        if (measured) {
            source = "measured costs (" + sourceOf(tx, "FL-01") + ")";
        } else if (partly) {
            source = "partly measured costs (" + full + " of " + TxKind.values().length + " kinds)";
        } else {
            source = estimateSource;
        }

        double eh = Double.NaN;
        FieldLabData.Section ehs = tx == null ? null : tx.child(FieldLabKeys.Tx.EH_TIMEOUT);
        if (ehs != null) {
            Distribution d = ehs.dist(FieldLabKeys.Tx.EH_BULK);
            eh = d != null && d.isValid() ? d.p50 : ehs.number(FieldLabKeys.Tx.EH_BULK);
        }
        ehTimeoutMeasured = eh > 0;
        ehTimeoutMs = ehTimeoutMeasured ? eh : EH_TIMEOUT_MS;

        double floor = Double.NaN;
        double rate = Double.NaN;
        Distribution size = null;
        double sizeConst = Double.NaN;
        Distribution q = null;
        Distribution b = null;
        Distribution e = null;
        String qv = "";
        if (loop != null) {
            Distribution fd = loop.dist(FieldLabKeys.Loop.FLOOR_MS);
            floor = fd != null && fd.isValid() ? fd.p50 : loop.number(FieldLabKeys.Loop.FLOOR_MS);
            FieldLabData.Section sp = loop.child(FieldLabKeys.Loop.SPIKES);
            if (sp != null) {
                rate = sp.number(FieldLabKeys.Loop.SPIKE_RATE_PER_LOOP);
                Distribution sd = sp.dist(FieldLabKeys.Loop.SPIKE_SIZE_MS);
                if (sd != null && sd.isValid()) {
                    size = sd;
                } else {
                    sizeConst = sp.number(FieldLabKeys.Loop.SPIKE_SIZE_MS);
                }
            }
            q = variant(loop, FieldLabKeys.Loop.QUIET);
            qv = variantName(loop, FieldLabKeys.Loop.QUIET);
            b = variant(loop, FieldLabKeys.Loop.BUSY);
            e = qv.isEmpty() ? null : variantDist(loop, FieldLabKeys.Loop.EMPTY, qv);
        }
        floorMeasured = floor >= 0;
        floorMs = floorMeasured ? floor : 0.0;
        // A clean run (no spikes at all) is measured too: rate 0 needs no size (M2 review m1).
        spikesMeasured = rate >= 0 && rate <= 1 && (rate == 0 || size != null || sizeConst >= 0);
        spikeRate = spikesMeasured ? rate : SimTiming.SPIKE_RATE;
        spikeSize = spikesMeasured ? size : null;
        spikeSizeConstMs = spikesMeasured && size == null ? sizeConst : Double.NaN;
        quiet = q;
        busy = b;
        empty = e;
        quietVariant = qv;
        loopSource = q != null || floorMeasured || spikesMeasured
                ? "measured loop periods (" + sourceOf(loop, "FL-02") + ")" : "no histogram [est]";
    }

    // ------------------------------------------------------------------------------------------------ factories

    /** The estimated middle case, without reading a file. */
    public static IoCostTable middleCase() {
        return new IoCostTable("estimated costs (ARCHITECTURE.md 5.7 middle case)", null);
    }

    /**
     * Reads {@code data/fieldlab.json} (found by walking up from the working folder). An empty {@code values} block
     * gives the middle case; a missing or unreadable file gives the middle case and says so.
     */
    public static IoCostTable load() {
        File f = FieldLabData.find();
        if (f == null) {
            return new IoCostTable("estimated costs (data/fieldlab.json not found)", null);
        }
        return load(f);
    }

    /** Reads one {@code fieldlab.json} file (a fixture or the real file). */
    public static IoCostTable load(File f) {
        FieldLabData data;
        try {
            data = FieldLabData.load(f);
        } catch (Exception e) {
            return new IoCostTable("estimated costs (data/fieldlab.json unreadable: " + e.getMessage() + ")", null);
        }
        return of(data);
    }

    /** A table from parsed FieldLab data. */
    public static IoCostTable of(FieldLabData data) {
        if (data == null || data.isEmpty()) {
            return middleCase();
        }
        return new IoCostTable("estimated costs (ARCHITECTURE.md 5.7 middle case; no txCostsMs in data/fieldlab.json)",
                data);
    }

    // ------------------------------------------------------------------------------------------------ per kind

    /** One transaction's cost by kind, ms: the middle case, or the mixture's mean of fine medians when measured. */
    public double costMs(TxKind kind) {
        return costMs[kind.ordinal()];
    }

    /**
     * The p95 cost of one transaction of a kind, ms: the mixture's mean of fine p95s (a measured p95, or the middle
     * case times the log-normal p95 factor exp(1.645 x 0.2)) [est: a mean of p95s, not the mixture's own p95].
     */
    public double costP95Ms(TxKind kind) {
        int[] mix = MIX[kind.ordinal()];
        if (!kindDrawn[kind.ordinal()]) {
            return middleMs(kind) * StrictMath.exp(Z95 * SimTiming.JITTER_SIGMA);
        }
        double sum = 0;
        for (int f : mix) {
            sum += fine[f] != null ? fine[f].p95 : fineMiddleMs(f) * StrictMath.exp(Z95 * SimTiming.JITTER_SIGMA);
        }
        return sum / mix.length;
    }

    /** Compute time per loop on the main thread, ms (the median). */
    public double computeMs() {
        return COMPUTE_MS;
    }

    /** True when at least one fine kind of {@code kind} is measured: {@link SimTiming} draws it from the mixture. */
    public boolean kindMeasured(TxKind kind) {
        return kindDrawn[kind.ordinal()];
    }

    /** True when every fine kind of {@code kind} is measured (the "k of 8 kinds" count). */
    public boolean kindFullyMeasured(TxKind kind) {
        return kindFull[kind.ordinal()];
    }

    /** Kinds with every fine cost measured. */
    public int kindsMeasured() {
        return kindsMeasured;
    }

    /** Fine kinds in a kind's mixture. */
    public int mixSize(TxKind kind) {
        return MIX[kind.ordinal()].length;
    }

    /** The {@code i}-th fine kind of a kind's mixture. */
    public int mixFine(TxKind kind, int i) {
        return MIX[kind.ordinal()][i];
    }

    /** Picks a fine kind of a kind's mixture (equal weights) from a uniform draw {@code u} in [0, 1). */
    public int pickFine(TxKind kind, double u) {
        int[] mix = MIX[kind.ordinal()];
        int i = (int) (u * mix.length);
        return mix[Math.min(mix.length - 1, Math.max(0, i))];
    }

    // ------------------------------------------------------------------------------------------------ per fine kind

    /** The index of a {@code txCostsMs} key, or -1. */
    public static int fineIndex(String key) {
        for (int f = 0; f < FINE_COUNT; f++) {
            if (FINE_KEYS[f].equals(key)) {
                return f;
            }
        }
        return -1;
    }

    /** True when FieldLab measured this fine kind. */
    public boolean fineMeasured(int f) {
        return fine[f] != null;
    }

    /** The measured distribution of a fine kind, or null. */
    public Distribution fineDistribution(int f) {
        return fine[f];
    }

    /** The middle-case median of a fine kind, ms (its {@link TxKind}'s ARCHITECTURE.md 5.7 value). */
    public double fineMiddleMs(int f) {
        switch (f) {
            case BULK_CH:
            case BULK_EH:
                return BULK_MS;
            case WRITE_MOTOR_CH:
            case WRITE_MOTOR_EH:
            case WRITE_SERVO:
            case WRITE_CR_SERVO:
                return WRITE_MS;
            case MODE_CHANGE:
                return SLOW_WRITE_MS;
            default:
                return I2C_MS;
        }
    }

    /** The median of a fine kind, ms: measured p50, else the middle case. */
    public double fineMedianMs(int f) {
        return fine[f] != null ? fine[f].p50 : fineMiddleMs(f);
    }

    /** One draw of a measured fine kind's cost, ms, from a uniform {@code u} (inverse CDF over its bins). */
    public double fineSampleMs(int f, double u) {
        return fine[f].sample(u);
    }

    // ------------------------------------------------------------------------------------------------ loop (FL-02)

    /** The EH call timeout, ms: {@code txCostsMs.ehTimeout.bulk} p50 when measured (M2-PLAN.md G23), else 100 [est]. */
    public double ehTimeoutMs() {
        return ehTimeoutMs;
    }

    public boolean ehTimeoutMeasured() {
        return ehTimeoutMeasured;
    }

    /** The SDK's per-loop floor T, ms ({@code loopPeriodMs.floorMs}, FL-02's EMPTY p50); 0 when not measured. */
    public double floorMs() {
        return floorMs;
    }

    public boolean floorMeasured() {
        return floorMeasured;
    }

    /** True when FL-02 measured the spike process ({@code loopPeriodMs.spikes}). */
    public boolean spikesMeasured() {
        return spikesMeasured;
    }

    /** Spikes per loop: FL-02's {@code spikes.ratePerLoop}, else M1's 0.3% [est]. */
    public double spikeRate() {
        return spikeRate;
    }

    /**
     * One measured spike size, ms, from a uniform {@code u}: a draw from {@code spikes.sizeMs} (ms over the QUIET p50,
     * {@code FieldLabKeys.Loop}), added to the loop's end as M1's spike is.
     */
    public double spikeSizeMs(double u) {
        return spikeSize != null ? spikeSize.sample(u) : spikeSizeConstMs;
    }

    /** FL-02's QUIET loop-period histogram (the competition variant, else the laptop one), or null. */
    public Distribution quietPeriods() {
        return quiet;
    }

    /** The variant {@link #quietPeriods} came from ({@code competition}, {@code laptop}, or empty). */
    public String quietVariant() {
        return quietVariant;
    }

    /** The variant the loop-period check compares in ({@link #quietVariant()}; empty without a QUIET histogram). */
    public String loopVariant() {
        return quietVariant;
    }

    /** FL-02's EMPTY loop-period histogram of the same variant as {@link #quietPeriods()}, or null. */
    public Distribution emptyPeriods() {
        return empty;
    }

    /**
     * The per-loop overhead of FL-02's own loop, ms: the EMPTY p50 of the QUIET histogram's variant (the SDK's loop plus
     * FieldLab's loop body: the guard, the GC-stat reads, the 5 Hz screen, {@code Kinetic.loop()}), charged on top of
     * the mix's ops by {@code LoopPeriodSampler} (M2 review M1); the measured floor T when that variant has no EMPTY
     * run; 0 with neither.
     */
    public double loopOverheadMs() {
        if (empty != null) {
            return empty.p50;
        }
        return floorMs;
    }

    /** Where {@link #loopOverheadMs()} came from, for the report. */
    public String loopOverheadSource() {
        if (empty != null) {
            return "EMPTY " + quietVariant + " p50";
        }
        return floorMeasured ? "floorMs (no EMPTY " + (quietVariant.isEmpty() ? "" : quietVariant + " ") + "run)"
                : "none measured [est]";
    }

    /** FL-02's BUSY loop-period histogram (report only), or null. */
    public Distribution busyPeriods() {
        return busy;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static double middleMs(TxKind k) {
        switch (k) {
            case BULK:
            case EH_PROBE:
                return BULK_MS;
            case WRITE:
                return WRITE_MS;
            case SLOW_WRITE:
                return SLOW_WRITE_MS;
            default:
                return I2C_MS;
        }
    }

    /** A mix's period histogram: the {@code competition} variant (match loops), else {@code laptop}, else the key. */
    private static Distribution variant(FieldLabData.Section loop, String mix) {
        FieldLabData.Section m = loop.child(mix);
        if (m != null) {
            Distribution c = m.dist(FieldLabKeys.Loop.COMPETITION);
            if (c != null && c.isValid()) {
                return c;
            }
            Distribution l = m.dist(FieldLabKeys.Loop.LAPTOP);
            if (l != null && l.isValid()) {
                return l;
            }
        }
        Distribution d = loop.dist(mix);
        return d != null && d.isValid() ? d : null;
    }

    /** One mix's histogram in one variant, or null. */
    private static Distribution variantDist(FieldLabData.Section loop, String mix, String variant) {
        FieldLabData.Section m = loop.child(mix);
        Distribution d = m == null ? null : m.dist(variant);
        return d != null && d.isValid() ? d : null;
    }

    private static String variantName(FieldLabData.Section loop, String mix) {
        FieldLabData.Section m = loop.child(mix);
        if (m != null) {
            Distribution c = m.dist(FieldLabKeys.Loop.COMPETITION);
            if (c != null && c.isValid()) {
                return FieldLabKeys.Loop.COMPETITION;
            }
            Distribution l = m.dist(FieldLabKeys.Loop.LAPTOP);
            if (l != null && l.isValid()) {
                return FieldLabKeys.Loop.LAPTOP;
            }
        }
        return "";
    }

    private static String sourceOf(FieldLabData.Section s, String card) {
        String src = s == null ? null : s.source();
        return src == null || src.isEmpty() ? "FieldLab " + card : src;
    }
}
