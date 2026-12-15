package org.firstinspires.ftc.shared.bench;

/**
 * FL-02's synthetic loops (TEST-PLAN.md 8.4, M2-PLAN.md 3.2): the hub card runs them, and the sim's
 * {@code LoopPeriodSampler} charges the same ops at the measured costs. Every mix starts each loop with its reads and
 * ends with its writes:
 * <ul>
 *   <li><b>EMPTY</b>: no hardware call (the SDK loop floor);</li>
 *   <li><b>QUIET</b>: CH and EH bulk reads, the Pinpoint, the paced I2C slots of ARCHITECTURE.md 5.5 with the front
 *       REV 2m armed (status poll on loop mod 3 = 0; battery due on loop mod 10 = 1; IMU due on loop mod 25 = 2, two
 *       transactions; no two paced reads in one loop: a due read waits for the next free loop, the IMU before the
 *       battery), and 6 writes (4 CH motors, 1 EH motor, 1 servo [est]);</li>
 *   <li><b>BUSY</b>: QUIET plus the Color V3 every loop and 10 writes (4 CH motors, 2 EH motors, 2 servos, 2 CR servos
 *       [est]); on the hub the Limelight poller and the worker run beside it (not ops of the loop).</li>
 * </ul>
 * The paced slots copy {@code QbTuning.Io} ({@code TxMixSyncTest} keeps them equal and checks the schedule against
 * Queen Bee's {@code I2cSchedule} loop by loop). The front range read is not in the mix: it follows a ready status, which
 * a synthetic loop cannot know; FL-01 times it on its own. {@link #ops} is a pure function of the loop index and
 * allocation-free.
 */
public final class TxMix {
    /** ARCHITECTURE.md 5.5 slots (equal to {@code QbTuning.Io}; checked by {@code TxMixSyncTest}). */
    public static final int FRONT_MOD = 3;
    public static final int BATTERY_MOD = 10;
    public static final int BATTERY_SLOT = 1;
    public static final int IMU_MOD = 25;
    public static final int IMU_SLOT = 2;
    /** Transactions per paced IMU read (the angles and the rate). */
    public static final int IMU_READS = 2;
    /** The most ops one loop of any mix can hold (size the caller's array with it). */
    public static final int MAX_OPS = 24;

    public static final TxMix EMPTY = new TxMix("EMPTY", false, false, new MixOp[0]);
    public static final TxMix QUIET = new TxMix("QUIET", true, false, new MixOp[]{
            MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH,
            MixOp.WRITE_MOTOR_EH, MixOp.WRITE_SERVO});
    public static final TxMix BUSY = new TxMix("BUSY", true, true, new MixOp[]{
            MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH, MixOp.WRITE_MOTOR_CH,
            MixOp.WRITE_MOTOR_EH, MixOp.WRITE_MOTOR_EH, MixOp.WRITE_SERVO, MixOp.WRITE_SERVO,
            MixOp.WRITE_CR_SERVO, MixOp.WRITE_CR_SERVO});

    /** The three mixes, in FL-02's run order. */
    public static TxMix[] all() {
        return new TxMix[]{EMPTY, QUIET, BUSY};
    }

    /** The mix named {@code EMPTY}, {@code QUIET}, or {@code BUSY} (any case); throws IllegalArgumentException. */
    public static TxMix byName(String name) {
        for (TxMix m : all()) {
            if (m.name.equalsIgnoreCase(name)) {
                return m;
            }
        }
        throw new IllegalArgumentException("unknown mix " + name);
    }

    private final String name;
    private final boolean hardware;
    private final boolean colorEveryLoop;
    private final MixOp[] writes;

    private TxMix(String name, boolean hardware, boolean colorEveryLoop, MixOp[] writes) {
        this.name = name;
        this.hardware = hardware;
        this.colorEveryLoop = colorEveryLoop;
        this.writes = writes;
    }

    public String name() {
        return name;
    }

    /** True for BUSY: on the hub the Limelight poller and the worker thread run beside the loop. */
    public boolean sideThreads() {
        return colorEveryLoop;
    }

    /** Writes per loop (0, 6, or 10). */
    public int writesPerLoop() {
        return writes.length;
    }

    /**
     * Fills {@code out} (at least {@link #MAX_OPS} long) with loop {@code loop}'s ops in order and returns their count.
     * Loop indices start at 0, as {@code I2cSchedule.plan}'s. Allocation-free.
     */
    public int ops(long loop, MixOp[] out) {
        if (!hardware) {
            return 0;
        }
        int n = 0;
        out[n++] = MixOp.BULK_CH;
        out[n++] = MixOp.BULK_EH;
        out[n++] = MixOp.I2C_PINPOINT;
        if (colorEveryLoop) {
            out[n++] = MixOp.I2C_COLOR_V3;
        }
        if (frontPoll(loop)) {
            out[n++] = MixOp.I2C_REV2M_STATUS;
        } else if (imuRead(loop)) {
            for (int k = 0; k < IMU_READS; k++) {
                out[n++] = MixOp.I2C_IMU;
            }
        } else if (batteryRead(loop)) {
            out[n++] = MixOp.BATTERY_READ;
        }
        for (MixOp w : writes) {
            out[n++] = w;
        }
        return n;
    }

    /** The front REV 2m status poll is on this loop. */
    public static boolean frontPoll(long loop) {
        return loop >= 0 && loop % FRONT_MOD == 0;
    }

    /** The paced IMU read is on this loop: the first loop not taken by the front poll at or after the last IMU due loop. */
    public static boolean imuRead(long loop) {
        if (loop < 0 || frontPoll(loop)) {
            return false;
        }
        long due = lastDue(loop, IMU_MOD, IMU_SLOT);
        if (due < 0) {
            return false;
        }
        long f = due;
        while (frontPoll(f)) {
            f++;
        }
        return f == loop;
    }

    /** The battery read is on this loop: the first loop free of the front poll and the IMU at or after its due loop. */
    public static boolean batteryRead(long loop) {
        if (loop < 0 || frontPoll(loop) || imuRead(loop)) {
            return false;
        }
        long due = lastDue(loop, BATTERY_MOD, BATTERY_SLOT);
        if (due < 0) {
            return false;
        }
        long f = due;
        while (frontPoll(f) || imuRead(f)) {
            f++;
        }
        return f == loop;
    }

    /** The latest loop at or before {@code loop} with {@code index mod mod == slot}, or -1. */
    private static long lastDue(long loop, int mod, int slot) {
        long r = ((loop - slot) % mod + mod) % mod;
        return loop - r;
    }

    @Override
    public String toString() {
        return name;
    }
}
