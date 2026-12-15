package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * FL-01 Hub Costs (Stand-back, robot on blocks: the Costs step creeps the wheels, so a 3 s countdown follows A and
 * START; TEST-PLAN.md 8.4 FL-01, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 3.1). Steps picked
 * with the D-pad (in INIT, or after a step ends, then A):
 * <ol>
 *   <li><b>Costs</b>: per kind, 200 warm-up and 2,000 timed calls in MANUAL bulk mode: the CH and EH bulk reads (the
 *       first read after a cache clear), the Pinpoint, the hub IMU, the Color V3, CH motor writes on the four drive
 *       motors alternating 0.05 and 0.06 (the wheels creep on blocks), EH motor, servo, and CR servo writes on the spare
 *       ports (nothing attached, G15), a mode change, the battery voltage, and a motor current read;</li>
 *   <li><b>REV 2m</b> (bracket sensor): the SDK {@code getDistance} back to back and 20, 33, and 50 ms apart, then the
 *       register path through {@code I2cDeviceSynch} (the result-ready status poll alone; the range read plus the
 *       interrupt clear), or a note that the SDK path cannot read the status register (decision A14);</li>
 *   <li><b>EH timeout</b>: outputs at zero; the person pulls the RS-485 cable at the prompt; the first failing EH bulk
 *       reads, one EH {@code setPower}, whether a probe on a side thread stalls CH bulk reads, then the reconnect;</li>
 *   <li><b>I2C fail</b>: the person unplugs the Pinpoint, then the Color V3, then the REV 2m at the prompts; how each
 *       failed read is reported (exception, zeros, stale, or changed) and how long it takes;</li>
 *   <li><b>Flags</b>: whether the over-current bit comes from the bulk data.</li>
 * </ol>
 * Each step writes its own FL-01 file (mode = the step). Rows: {@code section,kind,i,ns,note} with {@code section} one
 * of {@code cost}, {@code rev2mGap}, {@code ehTimeout}, {@code i2cFail}, {@code flag} and {@code kind} the
 * {@code txCostsMs} key; the other words are {@link CardFormat}'s FL-01 row vocabulary, which the analyzer reads.
 * Timing runs in slices of {@link #SLICE_NS} per loop so the OpMode never blocks for long.
 */
@TeleOp(name = "FL-01 Hub Costs", group = "FieldLab")
public class Fl01HubCosts extends FieldLabOpMode {
    public static final int WARMUP = 200;
    public static final int TIMED = 2000;
    static final int GAP_CALLS = 100;
    static final int BACK_TO_BACK_CALLS = 200;
    static final int FAIL_READS = 20;
    static final int EH_FAIL_READS = 5;
    static final int BASELINE_READS = 200;
    static final double SIDE_PROBE_S = 3.0;
    static final double RECONNECT_TIMEOUT_S = 30.0;
    /** The longest wait for the EH side-probe thread to end, ms (it ends within one EH call). */
    static final long PROBE_JOIN_MS = 200L;
    /** The most timing work per loop [est]. */
    static final long SLICE_NS = 15_000_000L;
    /** CH bulk p50 during the side probe over this many times the baseline counts as a stall [est]. */
    static final double STALL_FACTOR = 2.0;
    /** An isOverCurrent() call under this share of a bulk read is served from the bulk data [est]. */
    static final double CACHED_SHARE = 0.25;
    static final int RANGE_STATUS_REG = 0x13;
    static final int RANGE_RESULT_REG = 0x14 + 10;
    static final int RANGE_CLEAR_REG = 0x0B;

    static final String[] STEPS = {"Costs", "REV 2m", "EH timeout", "I2C fail", "Flags"};
    static final String[] STEP_MODES = {CardFormat.FL01_COST, "rev2m", CardFormat.FL01_EH_TIMEOUT,
        CardFormat.FL01_I2C_FAIL, CardFormat.FL01_FLAG};

    static final int C_SECTION = 0;
    static final int C_KIND = 1;
    static final int C_I = 2;
    static final int C_NS = 3;
    static final int C_NOTE = 4;

    /** One timed call. */
    interface Op {
        void run(int i) throws Exception;
    }

    private int pick;
    private int runningStep = -1;
    private boolean idle = true;
    private String lastFile = "";
    private String note = "";
    private CardFile file;
    private CsvTable.Writer rows;
    private Step step;
    private Exception lastError;

    @Override
    protected String card() {
        return "FL-01 Hub Costs";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.STAND_BACK; // the Costs step turns the drive motors (TEST-PLAN.md 8.4 start kinds)
    }

    @Override
    protected FieldLabGuard.Place place() {
        return FieldLabGuard.Place.BLOCKS;
    }

    @Override
    protected int keys() {
        return FieldLabGuard.DPAD_UP | FieldLabGuard.DPAD_DOWN;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onInitLoop() {
        pickWithDpad();
    }

    private void pickWithDpad() {
        if (guard.pressed(FieldLabGuard.DPAD_UP)) {
            pick = (pick + STEPS.length - 1) % STEPS.length;
        }
        if (guard.pressed(FieldLabGuard.DPAD_DOWN)) {
            pick = (pick + 1) % STEPS.length;
        }
    }

    @Override
    protected void onStart() {
        idle = true;
        startStep(pick);
    }

    private void startStep(int s) {
        if (!guard.running()) {
            return; // not confirmed yet: started on the first running loop
        }
        runningStep = s;
        idle = false;
        note = "";
        file = CardFile.open(CardFormat.FL01, 40_000).hub(dev.firmwareLine());
        rows = file.rows();
        screen.file(file.name());
        switch (s) {
            case 0:
                step = new CostsStep();
                break;
            case 1:
                step = new Rev2mStep();
                break;
            case 2:
                step = new EhTimeoutStep();
                break;
            case 3:
                step = new I2cFailStep();
                break;
            default:
                step = new FlagsStep();
                break;
        }
    }

    @Override
    protected void onLoop(long nowNs) {
        if (idle) {
            pickWithDpad();
            if (runningStep < 0 && guard.running()) {
                startStep(pick); // confirmed after START
            } else if (runningStep >= 0 && guard.pressed(FieldLabGuard.A) && guard.question() == null) {
                startStep(pick);
            }
            return;
        }
        boolean done;
        try {
            done = step.tick(nowNs);
        } catch (Exception e) {
            note = "step failed: " + e.getClass().getSimpleName();
            done = true;
        }
        if (done) {
            dev.zeroAll();
            finishStep();
        }
    }

    private void finishStep() {
        idle = true;
        try {
            File out = file.write(STEP_MODES[runningStep]);
            lastFile = out.getName();
            screen.file(lastFile);
        } catch (Exception e) {
            lastFile = "FILE NOT WRITTEN: " + e.getMessage();
        }
        pick = (runningStep + 1) % STEPS.length;
    }

    @Override
    protected void onGuardStop() {
        closeStep();
        if (!idle && rows != null && rows.size() > 0) {
            finishStep(); // keep what was measured
        }
    }

    @Override
    protected void onStop() {
        closeStep();
        if (!idle && rows != null && rows.size() > 0) {
            finishStep(); // keep what was measured
        }
    }

    /** Ends the step's own threads (the EH side probe), so none outlives the card. */
    private void closeStep() {
        if (step != null) {
            step.close();
        }
    }

    @Override
    protected void onScreen() {
        if (idle) {
            StringBuilder b = new StringBuilder("Pick a step (D-pad): ");
            for (int i = 0; i < STEPS.length; i++) {
                b.append(i == pick ? "[" + (i + 1) + " " + STEPS[i] + "]" : (i + 1) + " " + STEPS[i]).append(' ');
            }
            screen.step(runningStep < 0 ? "INIT: pick a step, confirm blocks with A, then START"
                    : "step done: D-pad picks the next step, A runs it");
            screen.line(b.toString().trim());
            if (!lastFile.isEmpty()) {
                screen.line("Last file: " + lastFile);
            }
        } else {
            screen.step((runningStep + 1) + " " + STEPS[runningStep]);
            screen.progress(step.progress());
        }
        if (!note.isEmpty()) {
            screen.line(note);
        }
    }

    // ------------------------------------------------------------------------------------------------ row helpers

    private void row(String section, String kind, long i, long ns, String text) {
        if (rows.row() >= 0) {
            rows.set(C_SECTION, section).set(C_KIND, kind).set(C_I, i).set(C_NS, ns).set(C_NOTE, text);
        }
    }

    /** Times one call; -1 when it threw (lastError holds it). */
    private long time(Op op, int i) {
        long t0 = System.nanoTime();
        try {
            op.run(i);
        } catch (Exception e) {
            lastError = e;
            return -1L;
        }
        return System.nanoTime() - t0;
    }

    private static String errorName(Exception e) {
        return e == null ? "" : "exception " + e.getClass().getSimpleName();
    }

    private static long median(long[] v, int n) {
        if (n <= 0) {
            return 0L;
        }
        long[] c = Arrays.copyOf(v, n);
        Arrays.sort(c);
        return c[(n + 1) / 2 - 1];
    }

    private static boolean bulkOk(LynxModule m) {
        m.clearBulkCache();
        LynxModule.BulkData d = m.getBulkData();
        return d != null && !d.isFake() && !m.isNotResponding();
    }

    /** One step of the card. */
    private interface Step {
        /** One loop's work; true when the step is done. */
        boolean tick(long nowNs) throws Exception;

        String progress();

        /** Ends the step's own threads (called on every stop); a no-op for most steps. */
        default void close() {
        }
    }

    /** A kind timed WARMUP + TIMED times in slices. */
    private final class Timed {
        final String section;
        final String kind;
        final Op op;
        final int warmup;
        final int count;
        int done;
        int errors;

        Timed(String section, String kind, Op op, int warmup, int count) {
            this.section = section;
            this.kind = kind;
            this.op = op;
            this.warmup = warmup;
            this.count = count;
        }

        /** Runs one slice; true when finished. */
        boolean slice(long[] keep) {
            long end = System.nanoTime() + SLICE_NS;
            while (done < warmup + count && System.nanoTime() - end < 0) {
                int i = done - warmup;
                long ns = time(op, done);
                if (ns < 0) {
                    errors++;
                    if (i >= 0) {
                        row(section, kind, i, 0L, errorName(lastError));
                    }
                    if (errors >= 10) {
                        row(section, kind, CardFormat.FL01_NOT_A_SAMPLE, 0L, "stopped after 10 exceptions");
                        done = warmup + count;
                        return true;
                    }
                } else if (i >= 0) {
                    row(section, kind, i, ns, "");
                    if (keep != null && i < keep.length) {
                        keep[i] = ns;
                    }
                }
                done++;
            }
            return done >= warmup + count;
        }

        String progress() {
            return done < warmup ? "warm-up " + done + " of " + warmup : (done - warmup) + " of " + count;
        }
    }

    // ------------------------------------------------------------------------------------------------ 1. costs

    private final class CostsStep implements Step {
        final List<Timed> kinds = new ArrayList<>();
        int at;

        CostsStep() {
            final DcMotorEx[] drive = dev.drive();
            if (dev.ch != null) {
                kinds.add(new Timed(CardFormat.FL01_COST, Tx.BULK_CH, i -> bulkOk(dev.ch), WARMUP, TIMED));
            } else {
                row(CardFormat.FL01_COST, Tx.BULK_CH, CardFormat.FL01_NOT_A_SAMPLE, 0L, CardFormat.FL01_NOTE_ABSENT);
            }
            if (dev.eh != null) {
                kinds.add(new Timed(CardFormat.FL01_COST, Tx.BULK_EH, i -> bulkOk(dev.eh), WARMUP, TIMED));
            } else {
                row(CardFormat.FL01_COST, Tx.BULK_EH, CardFormat.FL01_NOT_A_SAMPLE, 0L, CardFormat.FL01_NOTE_ABSENT);
            }
            addIf(dev.pinpoint != null, Tx.I2C_PINPOINT, i -> dev.pinpoint.update());
            addIf(dev.imu != null && dev.imuOk(), Tx.I2C_IMU, i -> dev.imu.getRobotYawPitchRollAngles());
            addIf(dev.color != null, Tx.I2C_COLOR_V3, i -> dev.color.getNormalizedColors());
            addIf(dev.driveReady(), Tx.WRITE_MOTOR_CH,
                    i -> drive[i & 3].setPower(guard.clamp((i & 4) == 0 ? 0.05 : 0.06)));
            addIf(dev.motorEhSpare != null, Tx.WRITE_MOTOR_EH,
                    i -> dev.motorEhSpare.setPower(guard.clamp((i & 1) == 0 ? 0.05 : 0.06)));
            addIf(dev.servoSpare != null, Tx.WRITE_SERVO,
                    i -> dev.servoSpare.setPosition((i & 1) == 0 ? 0.50 : 0.51));
            addIf(dev.crServoSpare != null, Tx.WRITE_CR_SERVO,
                    i -> dev.crServoSpare.setPower(guard.clamp((i & 1) == 0 ? 0.05 : 0.06)));
            addIf(dev.motorEhSpare != null, Tx.MODE_CHANGE, i -> dev.motorEhSpare.setMode(
                    (i & 1) == 0 ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER));
            addIf(dev.ch != null, Tx.BATTERY_READ, i -> dev.ch.getInputVoltage(VoltageUnit.VOLTS));
            addIf(dev.frontLeft != null, Tx.CURRENT_READ, i -> dev.frontLeft.getCurrent(CurrentUnit.AMPS));
        }

        private void addIf(boolean present, String kind, Op op) {
            if (present) {
                kinds.add(new Timed(CardFormat.FL01_COST, kind, op, WARMUP, TIMED));
            } else {
                row(CardFormat.FL01_COST, kind, CardFormat.FL01_NOT_A_SAMPLE, 0L, CardFormat.FL01_NOTE_ABSENT);
            }
        }

        @Override
        public boolean tick(long nowNs) {
            if (at >= kinds.size()) {
                return true;
            }
            if (kinds.get(at).slice(null)) {
                dev.zeroAll();
                at++;
            }
            return at >= kinds.size();
        }

        @Override
        public String progress() {
            if (at >= kinds.size()) {
                return "done";
            }
            Timed k = kinds.get(at);
            return "kind " + (at + 1) + " of " + kinds.size() + " (" + k.kind + "): " + k.progress();
        }
    }

    // ------------------------------------------------------------------------------------------------ 2. REV 2m

    private final class Rev2mStep implements Step {
        final String[] gaps = {Tx.BACK_TO_BACK, Tx.GAP20, Tx.GAP33, Tx.GAP50};
        final long[] gapNs = {0L, 20_000_000L, 33_000_000L, 50_000_000L};
        int gap;
        int calls;
        long nextNs;
        Timed status;
        Timed range;
        I2cDeviceSynch client;
        boolean registerChecked;

        @Override
        public boolean tick(long nowNs) {
            if (dev.rev2m == null) {
                row(CardFormat.FL01_FLAG, Tx.REV2M_NOTE, 0L, 0L,
                        CardFormat.FL01_NOTE_ABSENT + ": no REV 2m bracket sensor");
                note = "No REV 2m (flRev2m): step skipped";
                return true;
            }
            if (gap < gaps.length) {
                int want = gap == 0 ? BACK_TO_BACK_CALLS : GAP_CALLS;
                long end = System.nanoTime() + SLICE_NS;
                while (calls < want && System.nanoTime() - end < 0 && nowNs - nextNs >= 0) {
                    long ns = time(i -> dev.rev2m.getDistance(DistanceUnit.MM), calls);
                    row(CardFormat.FL01_REV2M_GAP, gaps[gap], calls, Math.max(ns, 0L),
                            ns < 0 ? errorName(lastError) : "");
                    calls++;
                    if (gapNs[gap] > 0) {
                        nextNs = System.nanoTime() + gapNs[gap];
                        break;
                    }
                }
                if (calls >= want) {
                    gap++;
                    calls = 0;
                }
                return false;
            }
            if (!registerChecked) {
                registerChecked = true;
                try {
                    client = dev.rev2m.getDeviceClient();
                    client.read8(RANGE_STATUS_REG);
                } catch (Exception e) {
                    client = null;
                    String text = "SDK path cannot read the status register (" + errorName(e) + ")";
                    row(CardFormat.FL01_FLAG, Tx.REV2M_NOTE, 0L, 0L, text);
                    note = text + ": write it in the session log (decision A14)";
                    return true;
                }
                row(CardFormat.FL01_FLAG, Tx.REV2M_NOTE, 0L, 0L, "register path ok through I2cDeviceSynch");
                status = new Timed(CardFormat.FL01_COST, Tx.I2C_REV2M_STATUS, i -> client.read8(RANGE_STATUS_REG),
                        WARMUP, TIMED);
                range = new Timed(CardFormat.FL01_COST, Tx.I2C_REV2M_RANGE, i -> {
                    client.read(RANGE_RESULT_REG, 2);
                    client.write8(RANGE_CLEAR_REG, 0x01);
                }, WARMUP, TIMED);
            }
            if (status.done < status.warmup + status.count) {
                status.slice(null);
                return false;
            }
            return range.slice(null);
        }

        @Override
        public String progress() {
            if (gap < gaps.length) {
                return "getDistance " + gaps[gap] + ": " + calls;
            }
            if (status != null && status.done < status.warmup + status.count) {
                return "status poll: " + status.progress();
            }
            return range == null ? "" : "range read + clear: " + range.progress();
        }
    }

    // ------------------------------------------------------------------------------------------------ 3. EH timeout

    private final class EhTimeoutStep implements Step {
        int phase;
        int n;
        long[] baseline = new long[BASELINE_READS];
        long[] probe = new long[20_000];
        int probeN;
        long t0;
        volatile boolean probing;
        volatile long sideCalls;
        Thread side;

        @Override
        public boolean tick(long nowNs) throws Exception {
            if (dev.eh == null || dev.ch == null) {
                row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_BULK, CardFormat.FL01_NOT_A_SAMPLE, 0L,
                        CardFormat.FL01_NOTE_ABSENT + ": needs both hubs");
                return true;
            }
            switch (phase) {
                case 0: { // baseline CH bulk reads, outputs at zero, in slices
                    dev.zeroAll();
                    long end = System.nanoTime() + SLICE_NS;
                    while (n < BASELINE_READS && System.nanoTime() - end < 0) {
                        long ns = time(i -> bulkOk(dev.ch), n);
                        baseline[n] = Math.max(ns, 0L);
                        row(CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_CH_BASELINE, n, Math.max(ns, 0L), "");
                        n++;
                    }
                    if (n < BASELINE_READS) {
                        return false;
                    }
                    guard.ask("Pull the Expansion Hub's RS-485 cable at the Control Hub end, then press A");
                    phase = 1;
                    return false;
                }
                case 1:
                    if (guard.answered()) {
                        phase = 2;
                        n = 0;
                    }
                    return false;
                case 2: { // the first failing EH bulk reads
                    long ts = System.nanoTime();
                    boolean ok;
                    try {
                        ok = bulkOk(dev.eh);
                    } catch (Exception e) {
                        ok = false;
                    }
                    long ns = System.nanoTime() - ts;
                    row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_BULK, n, ns,
                            ok ? CardFormat.FL01_EH_OK : CardFormat.FL01_EH_FAIL);
                    if (!ok) {
                        n++;
                    }
                    if (n >= EH_FAIL_READS) {
                        if (dev.motorEhSpare == null) {
                            row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_SET_POWER, CardFormat.FL01_NOT_A_SAMPLE, 0L,
                                    CardFormat.FL01_NOTE_ABSENT + ": needs " + Devices.MOTOR_EH_SPARE);
                        } else {
                            long ws = System.nanoTime();
                            String text = "";
                            try {
                                dev.motorEhSpare.setPower(guard.clamp(0.05));
                            } catch (Exception e) {
                                text = errorName(e);
                            }
                            row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_SET_POWER, 0L, System.nanoTime() - ws, text);
                        }
                        dev.zeroAll();
                        startSideProbe();
                        t0 = System.nanoTime();
                        phase = 3;
                    }
                    return false;
                }
                case 3: { // CH bulk reads while a side thread probes the EH
                    long end = System.nanoTime() + SLICE_NS;
                    while (System.nanoTime() - end < 0 && probeN < probe.length) {
                        long ns = time(i -> bulkOk(dev.ch), probeN);
                        probe[probeN] = Math.max(ns, 0L);
                        row(CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_CH_SIDE_PROBE, probeN, Math.max(ns, 0L), "");
                        probeN++;
                    }
                    if (seconds(t0, System.nanoTime()) >= SIDE_PROBE_S || probeN >= probe.length) {
                        close();
                        long b = median(baseline, BASELINE_READS);
                        long p = median(probe, probeN);
                        boolean stalls = p > STALL_FACTOR * b;
                        row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_SIDE_THREAD_STALLS_CH, 0L, p, Boolean.toString(stalls));
                        row(CardFormat.FL01_EH_TIMEOUT, CardFormat.FL01_SIDE_PROBE_CALLS, 0L, sideCalls, "");
                        note = String.format(Locale.US, "CH bulk p50 %.2f ms baseline, %.2f ms with a side probe: %s",
                                b / 1e6, p / 1e6, stalls ? "STALLS" : "no stall");
                        guard.ask("Now plug it back in (the RS-485 cable), then press A");
                        phase = 4;
                    }
                    return false;
                }
                case 4:
                    if (guard.answered()) {
                        t0 = System.nanoTime();
                        phase = 5;
                    }
                    return false;
                default: { // reconnect
                    boolean ok;
                    try {
                        ok = bulkOk(dev.eh);
                    } catch (Exception e) {
                        ok = false;
                    }
                    long since = System.nanoTime() - t0;
                    if (ok) {
                        row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_RECONNECT, 0L, since, "EH back");
                        note = "EH back after " + String.format(Locale.US, "%.1f s", since / 1e9);
                        dev.manualBulk();
                        return true;
                    }
                    if (since / 1e9 > RECONNECT_TIMEOUT_S) {
                        row(CardFormat.FL01_EH_TIMEOUT, Tx.EH_RECONNECT, CardFormat.FL01_NOT_A_SAMPLE, since,
                                "no reconnect in 30 s");
                        note = "EH not back after 30 s: check the cable, restart the robot";
                        return true;
                    }
                    return false;
                }
            }
        }

        @Override
        public void close() {
            probing = false;
            Thread t = side;
            if (t != null) {
                try {
                    t.join(PROBE_JOIN_MS); // one EH call at most; never long inside loop() or stop()
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
                if (t.isAlive()) {
                    file.put("sideProbeStillAlive", "true");
                }
            }
        }

        private void startSideProbe() {
            probing = true;
            side = new Thread(() -> {
                while (probing) {
                    try {
                        bulkOk(dev.eh);
                    } catch (Exception e) {
                        // Expected while the cable is out.
                    }
                    sideCalls = sideCalls + 1;
                }
            }, "FlEhProbe");
            side.setDaemon(true);
            side.start();
        }

        @Override
        public String progress() {
            switch (phase) {
                case 0:
                    return "baseline CH bulk reads";
                case 1:
                    return "waiting: pull the RS-485 cable, then A";
                case 2:
                    return "EH bulk reads: " + n + " of " + EH_FAIL_READS + " failed";
                case 3:
                    return "side-thread probe: " + probeN + " CH reads";
                case 4:
                    return "waiting: plug it back in, then A";
                default:
                    return "waiting for the EH to come back";
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ 4. I2C fail

    private final class I2cFailStep implements Step {
        final List<String> names = new ArrayList<>();
        int at;
        int phase;
        int n;
        double[] reference;

        I2cFailStep() {
            if (dev.pinpoint != null) {
                names.add(Tx.FAIL_PINPOINT);
            }
            if (dev.color != null) {
                names.add(Tx.FAIL_COLOR_V3);
            }
            if (dev.rev2m != null) {
                names.add(Tx.FAIL_REV2M);
            }
        }

        private String label(String name) {
            switch (name) {
                case Tx.FAIL_PINPOINT:
                    return "Pinpoint";
                case Tx.FAIL_COLOR_V3:
                    return "Color V3 (flColor)";
                default:
                    return "REV 2m (flRev2m)";
            }
        }

        /** One read as numbers (exceptions propagate). */
        private double[] read(String name) {
            switch (name) {
                case Tx.FAIL_PINPOINT:
                    dev.pinpoint.update();
                    return new double[] {dev.pinpoint.getPosX(DistanceUnit.MM), dev.pinpoint.getPosY(DistanceUnit.MM),
                        dev.pinpoint.getHeading(AngleUnit.RADIANS), dev.pinpoint.getEncoderX(),
                        dev.pinpoint.getEncoderY()};
                case Tx.FAIL_COLOR_V3:
                    NormalizedRGBA c = dev.color.getNormalizedColors();
                    return new double[] {c.red, c.green, c.blue, c.alpha};
                default:
                    return new double[] {dev.rev2m.getDistance(DistanceUnit.MM)};
            }
        }

        @Override
        public boolean tick(long nowNs) {
            if (at >= names.size()) {
                if (names.isEmpty()) {
                    row(CardFormat.FL01_I2C_FAIL, Tx.FAIL_PINPOINT, CardFormat.FL01_NOT_A_SAMPLE, 0L,
                            CardFormat.FL01_NOTE_ABSENT + ": no I2C device to test");
                }
                return true;
            }
            String name = names.get(at);
            switch (phase) {
                case 0:
                    try {
                        reference = read(name);
                    } catch (Exception e) {
                        reference = null;
                    }
                    guard.ask("Unplug the " + label(name) + " I2C cable, then press A");
                    phase = 1;
                    return false;
                case 1:
                    if (guard.answered()) {
                        phase = 2;
                        n = 0;
                    }
                    return false;
                case 2: {
                    long t0 = System.nanoTime();
                    String how;
                    try {
                        double[] v = read(name);
                        how = classify(v, reference);
                    } catch (Exception e) {
                        how = Tx.REPORTED_EXCEPTION + " " + e.getClass().getSimpleName();
                    }
                    row(CardFormat.FL01_I2C_FAIL, name, n, System.nanoTime() - t0, how);
                    n++;
                    if (n >= FAIL_READS) {
                        guard.ask("Plug the " + label(name) + " cable back in"
                                + (Tx.FAIL_PINPOINT.equals(name) ? ", wait for READY," : "") + " then press A");
                        phase = 3;
                    }
                    return false;
                }
                default:
                    if (guard.answered()) {
                        at++;
                        phase = 0;
                    }
                    return false;
            }
        }

        @Override
        public String progress() {
            if (at >= names.size()) {
                return "done";
            }
            String s = label(names.get(at)) + ": ";
            if (phase == 2) {
                return s + n + " of " + FAIL_READS + " failed reads";
            }
            if (phase == 3 && Tx.FAIL_PINPOINT.equals(names.get(at))) {
                return s + dev.pinpointLine(reads);
            }
            return s + (phase <= 1 ? "unplug, then A" : "plug back in, then A");
        }
    }

    /** How a read with the cable out was reported: zeros, stale (equal to the last good read), or changed. */
    static String classify(double[] v, double[] reference) {
        boolean zeros = true;
        for (double x : v) {
            if (x != 0.0) {
                zeros = false;
                break;
            }
        }
        if (zeros) {
            return Tx.REPORTED_ZEROS;
        }
        if (reference != null && Arrays.equals(v, reference)) {
            return Tx.REPORTED_STALE;
        }
        return Tx.REPORTED_CHANGED;
    }

    // ------------------------------------------------------------------------------------------------ 5. flags

    private final class FlagsStep implements Step {
        final long[] bulk = new long[BASELINE_READS];
        final long[] oc = new long[BASELINE_READS];
        boolean api;
        boolean begun;
        int i;

        @Override
        public boolean tick(long nowNs) {
            if (dev.ch == null || dev.frontLeft == null) {
                row(CardFormat.FL01_FLAG, Tx.OVER_CURRENT_BIT_IN_BULK, CardFormat.FL01_NOT_A_SAMPLE, 0L,
                        CardFormat.FL01_NOTE_ABSENT + ": needs the CH and frontLeft");
                return true;
            }
            if (!begun) {
                begun = true;
                try {
                    dev.ch.clearBulkCache();
                    dev.ch.getBulkData().isMotorOverCurrent(dev.frontLeft.getPortNumber());
                    api = true;
                } catch (Exception e) {
                    api = false;
                }
                return false;
            }
            long end = System.nanoTime() + SLICE_NS; // in slices, so the stop keys are read between them
            while (i < BASELINE_READS && System.nanoTime() - end < 0) {
                long b = time(k -> bulkOk(dev.ch), i);
                long o = time(k -> dev.frontLeft.isOverCurrent(), i);
                bulk[i] = Math.max(b, 0L);
                oc[i] = Math.max(o, 0L);
                row(CardFormat.FL01_FLAG, CardFormat.FL01_BULK_CH_REF, i, bulk[i], "");
                row(CardFormat.FL01_FLAG, CardFormat.FL01_OVER_CURRENT_AFTER_BULK, i, oc[i],
                        o < 0 ? errorName(lastError) : "");
                i++;
            }
            if (i < BASELINE_READS) {
                return false;
            }
            long b = median(bulk, BASELINE_READS);
            long o = median(oc, BASELINE_READS);
            boolean inBulk = api && o < CACHED_SHARE * b;
            row(CardFormat.FL01_FLAG, Tx.OVER_CURRENT_BIT_IN_BULK, 0L, o, Boolean.toString(inBulk));
            note = String.format(Locale.US, "Over-current bit in the bulk data: %s (isOverCurrent p50 %.3f ms, bulk "
                    + "p50 %.3f ms)", inBulk ? "yes" : "no", o / 1e6, b / 1e6);
            return true;
        }

        @Override
        public String progress() {
            return "over-current bit";
        }
    }
}
