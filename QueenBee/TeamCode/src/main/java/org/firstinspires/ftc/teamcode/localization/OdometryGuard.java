package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The odometry guard (LOCALIZATION.md 6.6.3, {@code PoseGuard} in AUTO-SPIN.md 4.1 patch 03; causes C3 and C5): every
 * Pinpoint reading passes here before history, health, the estimator, or the Pedro view see it. A refused reading holds the
 * last good pose (the coast of 6.2), so Pedro sees the held pose, never the refused one.
 * <p>
 * Refused, in this order (the first that fails is the reason): status not READY ({@link RejectReason#ODOM_NOT_READY}),
 * status {@code FAULT_BAD_READ} ({@link RejectReason#ODOM_BAD_READ}), NaN or infinite in any of x, y, heading, or the
 * three velocities ({@link RejectReason#ODOM_NAN}), exactly (0, 0, 0) while the last good pose was elsewhere
 * ({@link RejectReason#ODOM_ZERO}), and a move farther than {@code 1.5 x top speed x dt + 50 mm} (top speed from
 * {@code QbConfig.Drive.FREE_SPEED_MPS}, CAD-fed) or a turn faster than {@code Loc.ODOM_MAX_TURN_DPS} since the last good
 * reading ({@link RejectReason#ODOM_JUMP}); the 1.5 and the 50 mm are {@code Loc.ODOM_JUMP_SPEED_K} and
 * {@code Loc.ODOM_JUMP_MARGIN_M}.
 * <p>
 * <b>Reset confirmation (6.2, changed 2026-12-14).</b> A ZERO or JUMP reading is a reset candidate. It becomes a confirmed
 * reset only when {@code Loc.ODOM_RESET_CONFIRM} (3) READY readings in a row agree with each other (within the motion limit)
 * at the new pose; those readings are refused while they count, and the last is accepted with {@link Out#resetConfirmed}
 * set and the pose before and after, so {@code QbLocalizer} absorbs the jump into {@code T}. A change of
 * {@code OdometryInputs.resetCount} (a reset or recalibrate write landed, M1 R9, G4) marks a reset as expected
 * ({@link Out#resetExpected}); a jump still needs the agreeing readings (a single (0, 0, 0) is a failed read), and a landed
 * write with no jump is confirmed after the same number of clean readings, so the offset is always re-taken.
 * <p>
 * <b>Fault counting (two rules).</b> {@code Loc.ODOM_FAULT_RUN} (5) refusals in a row, or {@code Loc.ODOM_FAULT_WINDOW} (6)
 * refusals in the last {@code Loc.ODOM_FAULT_WINDOW_LOOPS} (20) loops (StarterBot patch 02), make {@link #unreliable()}
 * true: {@link RejectReason#ODOM_UNRELIABLE}, and
 * AUTO holds with zero drive power (CORE phase B wires the hold, G11). {@link Out#refusedForS} feeds the 0.5 s
 * {@code PINPOINT_LOST} rule of 6.2 (FUSION).
 * <p>
 * <b>Gyro-only turn</b> ({@link RejectReason#ODOM_GYRO_ONLY_TURN}, [B]): a heading change over {@code Loc.STILL_TURN_DEG}
 * within 1 s while both pods moved at most {@code Loc.GYRO_STILL_TICKS}. It is logged evidence for C1, never a refusal
 * (6.6.3 table): the reading is still accepted.
 * <p>
 * Pure Java, SI (the Pinpoint's mm become m here), no allocation after construction. Tunables are read through
 * {@link TuningView} slots looked up once at construction.
 */
public final class OdometryGuard {
    /** The longest fault window the ring holds (loops; the {@code Loc.ODOM_FAULT_WINDOW_LOOPS} range maximum). */
    public static final int MAX_WINDOW_LOOPS = 100;
    /** The gyro-only turn window (s, 6.6.3). */
    public static final double GYRO_ONLY_WINDOW_S = 1.0;
    /** A reading within this of (0, 0) and of heading 0 is "near zero" (a reset lands there; m and rad) [est]. */
    public static final double NEAR_ZERO_M = 0.050;
    public static final double NEAR_ZERO_RAD = Math.toRadians(5.0);
    /** The shortest time step the jump rule uses (s): two reads in the same instant may still differ by noise. */
    public static final double MIN_DT_S = 0.002;

    /** One loop's verdict, filled in place. */
    public static final class Out {
        /** The reading passed every check (also true on the loop a reset is confirmed). */
        public boolean accepted;
        /** Why it was refused, {@link RejectReason#NONE} when accepted. */
        public RejectReason reason = RejectReason.NONE;
        /** The pose to use this loop (the accepted reading, or the held last good one), Pinpoint frame, m and rad. */
        public double xM;
        public double yM;
        public double headingRad;
        /** Velocities to use (the accepted reading's, or 0 while held), Pinpoint frame, m/s and rad/s. */
        public double vxMps;
        public double vyMps;
        public double omegaRadPerS;
        /** A reset was confirmed on this loop: absorb the jump from {@link #beforeXM} to {@link #xM} into {@code T}. */
        public boolean resetConfirmed;
        /** The confirmed reset landed near (0, 0, 0) (a resetPosAndIMU or a power-up). */
        public boolean resetNearZero;
        /** {@code resetCount} moved since the last confirmed reset: a reset or recalibrate write landed. */
        public boolean resetExpected;
        /** The last good pose before the confirmed reset (m, rad). */
        public double beforeXM;
        public double beforeYM;
        public double beforeHeadingRad;
        /** A reset candidate is being confirmed (its readings are refused while they count). */
        public boolean confirming;
        /** Refusals in a row, and in the fault window. */
        public int inARow;
        public int inWindow;
        /** 5 in a row or the window rule: ODOM_UNRELIABLE. */
        public boolean unreliable;
        /** {@link #unreliable} became true on this loop (the event). */
        public boolean unreliableEvent;
        /** Seconds since the last accepted reading (0 when this one was accepted). */
        public double refusedForS;
        /** A gyro-only turn was seen on this loop ({@link RejectReason#ODOM_GYRO_ONLY_TURN}, logged only). */
        public boolean gyroOnlyTurn;
        /** The raw reading that was judged (for the refusal log), Pinpoint frame, m and rad. */
        public double rawXM;
        public double rawYM;
        public double rawHeadingRad;
    }

    private final Out out = new Out();
    private final TuningView view;
    private final int slotMaxTurn;
    private final int slotFaultWindow;
    private final int slotStillTicks;
    private final int slotStillTurn;
    private final int slotJumpK;
    private final int slotJumpMargin;
    private final int slotFaultRun;
    private final int slotWindowLoops;
    private final int slotConfirm;
    private final double topSpeedMps;

    private final boolean[] window = new boolean[MAX_WINDOW_LOOPS];
    private int windowIndex;
    private int windowCount;
    private int inARow;
    private boolean wasUnreliable;

    private boolean haveGood;
    private double goodX;
    private double goodY;
    private double goodH;
    private double goodVx;
    private double goodVy;
    private double goodOmega;
    private long goodNs;
    private long lastAcceptLoopNs;

    private int candidateReads;
    private double candX;
    private double candY;
    private double candH;
    private long candNs;

    private boolean haveResetCount;
    private int lastResetCount;
    private boolean resetExpected;
    private int expectedReads;
    private double expectedX;
    private double expectedY;
    private double expectedH;

    private boolean gyroOnlyArmed;
    private long gyroOnlyNs;
    private int gyroOnlyXTicks;
    private int gyroOnlyYTicks;
    private double gyroOnlyH;

    /** A guard over this tuning view, with the CAD-fed top speed. */
    public OdometryGuard(TuningView view) {
        this(view, QbConfig.Drive.FREE_SPEED_MPS);
    }

    /** A guard with an explicit top speed (m/s; tests). */
    public OdometryGuard(TuningView view, double topSpeedMps) {
        this.view = view;
        this.topSpeedMps = topSpeedMps;
        slotMaxTurn = slot(view, "Loc.ODOM_MAX_TURN_DPS");
        slotFaultWindow = slot(view, "Loc.ODOM_FAULT_WINDOW");
        slotStillTicks = slot(view, "Loc.GYRO_STILL_TICKS");
        slotStillTurn = slot(view, "Loc.STILL_TURN_DEG");
        slotJumpK = slot(view, "Loc.ODOM_JUMP_SPEED_K");
        slotJumpMargin = slot(view, "Loc.ODOM_JUMP_MARGIN_M");
        slotFaultRun = slot(view, "Loc.ODOM_FAULT_RUN");
        slotWindowLoops = slot(view, "Loc.ODOM_FAULT_WINDOW_LOOPS");
        slotConfirm = slot(view, "Loc.ODOM_RESET_CONFIRM");
    }

    /** A new OpMode: forget the last good pose, the fault window, and any candidate. */
    public void reset() {
        for (int i = 0; i < MAX_WINDOW_LOOPS; i++) {
            window[i] = false;
        }
        windowIndex = 0;
        windowCount = 0;
        inARow = 0;
        wasUnreliable = false;
        haveGood = false;
        candidateReads = 0;
        haveResetCount = false;
        resetExpected = false;
        gyroOnlyArmed = false;
    }

    /** This guard's result (filled in place by {@link #accept}). */
    public Out out() {
        return out;
    }

    /**
     * Judges one reading, fills {@link #out()}, and writes the odometry fields and events of {@code sig}. Returns
     * {@link Out#accepted}.
     *
     * @param raw this loop's logged Pinpoint inputs (never changed here)
     * @param ctx this loop's time
     * @param sig the guards' signals for this loop ({@code beginLoop} already ran)
     */
    public boolean accept(OdometryInputs raw, LoopContext ctx, LocSignals sig) {
        out.resetConfirmed = false;
        out.resetNearZero = false;
        out.gyroOnlyTurn = false;
        out.unreliableEvent = false;
        out.rawXM = raw.xMm * 0.001;
        out.rawYM = raw.yMm * 0.001;
        out.rawHeadingRad = raw.headingRad;

        if (!haveResetCount) {
            haveResetCount = true;
            lastResetCount = raw.resetCount;
        } else if (raw.resetCount != lastResetCount) {
            lastResetCount = raw.resetCount;
            resetExpected = true;
            expectedReads = 0;
            expectedX = goodX;
            expectedY = goodY;
            expectedH = goodH;
        }

        RejectReason r = judge(raw, out);
        boolean ok = r == RejectReason.NONE;
        if (ok && resetExpected && !out.resetConfirmed && candidateReads == 0) {
            // A landed write with no jump (a recalibrate that kept the heading, or a reset at the old pose): it still
            // counts once ODOM_RESET_CONFIRM clean readings agree, so the offset is re-taken (M1 R9, G4).
            expectedReads++;
            if (expectedReads >= confirmReads()) {
                out.resetConfirmed = true;
                out.resetNearZero = Math.abs(raw.xMm * 0.001) <= NEAR_ZERO_M && Math.abs(raw.yMm * 0.001) <= NEAR_ZERO_M
                        && Math.abs(Angles.normalize(raw.headingRad)) <= NEAR_ZERO_RAD;
                out.beforeXM = expectedX;
                out.beforeYM = expectedY;
                out.beforeHeadingRad = expectedH;
                resetExpected = false;
            }
        }
        if (ok) {
            take(raw, ctx);
            gyroOnly(raw, out);
        } else if (r == RejectReason.ODOM_NOT_READY || r == RejectReason.ODOM_BAD_READ || r == RejectReason.ODOM_NAN) {
            gyroOnlyArmed = false;
        }
        count(!ok);

        out.accepted = ok;
        out.reason = r;
        out.xM = goodX;
        out.yM = goodY;
        out.headingRad = goodH;
        out.vxMps = ok ? goodVx : 0.0;
        out.vyMps = ok ? goodVy : 0.0;
        out.omegaRadPerS = ok ? goodOmega : 0.0;
        out.confirming = candidateReads > 0;
        out.resetExpected = resetExpected;
        out.inARow = inARow;
        out.inWindow = windowCount;
        boolean unreliable = unreliable();
        out.unreliable = unreliable;
        out.unreliableEvent = unreliable && !wasUnreliable;
        wasUnreliable = unreliable;
        if (ok) {
            lastAcceptLoopNs = ctx.nowNs;
            out.refusedForS = 0.0;
        } else {
            out.refusedForS = haveGood ? (ctx.nowNs - lastAcceptLoopNs) * 1e-9 : ctx.tS;
        }
        publish(sig);
        return ok;
    }

    private void publish(LocSignals sig) {
        if (sig == null) {
            return;
        }
        sig.odomAccepted = out.accepted;
        sig.odomReason = out.accepted && out.gyroOnlyTurn ? RejectReason.ODOM_GYRO_ONLY_TURN : out.reason;
        sig.odomXM = out.xM;
        sig.odomYM = out.yM;
        sig.odomHeadingRad = out.headingRad;
        sig.resetSeen = out.resetConfirmed;
        sig.odomUnreliable = out.unreliable;
        if (!out.accepted) {
            sig.raise(LocSignals.EVT_ODOM_REFUSED);
        }
        if (out.resetConfirmed) {
            sig.raise(LocSignals.EVT_ODOM_RESET);
        }
        if (out.unreliableEvent) {
            sig.raise(LocSignals.EVT_ODOM_UNRELIABLE);
            sig.tripReason = RejectReason.ODOM_UNRELIABLE;
        }
    }

    /** {@code ODOM_FAULT_RUN} refusals in a row, or {@code ODOM_FAULT_WINDOW} in the last {@code ODOM_FAULT_WINDOW_LOOPS}. */
    public boolean unreliable() {
        int limit = count(view, slotFaultWindow);
        return inARow >= Math.max(1, count(view, slotFaultRun)) || (limit > 0 && windowCount >= limit);
    }

    private int confirmReads() {
        return Math.max(2, count(view, slotConfirm));
    }

    /** True once any reading was accepted this OpMode. */
    public boolean hasGoodPose() {
        return haveGood;
    }

    private RejectReason judge(OdometryInputs raw, Out out) {
        if (raw.status == OdometryInputs.Status.FAULT_BAD_READ) {
            candidateReads = 0;
            return RejectReason.ODOM_BAD_READ;
        }
        if (raw.status != OdometryInputs.Status.READY) {
            candidateReads = 0;
            return RejectReason.ODOM_NOT_READY;
        }
        if (!finite(raw.xMm) || !finite(raw.yMm) || !finite(raw.headingRad) || !finite(raw.vxMmPerS)
                || !finite(raw.vyMmPerS) || !finite(raw.omegaRadPerS)) {
            candidateReads = 0;
            return RejectReason.ODOM_NAN;
        }
        double x = raw.xMm * 0.001;
        double y = raw.yMm * 0.001;
        double h = raw.headingRad;
        if (!haveGood) {
            return RejectReason.NONE; // the first clean reading is the reference
        }
        boolean zero = raw.xMm == 0.0 && raw.yMm == 0.0 && raw.headingRad == 0.0;
        boolean goodWasZero = goodX == 0.0 && goodY == 0.0 && goodH == 0.0;
        RejectReason bad = RejectReason.NONE;
        if (zero && !goodWasZero) {
            bad = RejectReason.ODOM_ZERO;
        } else if (jump(goodX, goodY, goodH, goodNs, x, y, h, raw.sampleNs)) {
            bad = RejectReason.ODOM_JUMP;
        }
        if (bad == RejectReason.NONE) {
            candidateReads = 0; // agrees with the last good pose: a glitch, not a reset
            return RejectReason.NONE;
        }
        // A candidate reset: count readings that agree with each other at the new pose.
        if (candidateReads > 0 && !jump(candX, candY, candH, candNs, x, y, h, raw.sampleNs)) {
            candidateReads++;
        } else {
            candidateReads = 1;
        }
        candX = x;
        candY = y;
        candH = h;
        candNs = raw.sampleNs;
        if (candidateReads >= confirmReads()) {
            candidateReads = 0;
            out.resetConfirmed = true;
            out.resetNearZero = Math.abs(x) <= NEAR_ZERO_M && Math.abs(y) <= NEAR_ZERO_M
                    && Math.abs(Angles.normalize(h)) <= NEAR_ZERO_RAD;
            out.beforeXM = goodX;
            out.beforeYM = goodY;
            out.beforeHeadingRad = goodH;
            resetExpected = false;
            gyroOnlyArmed = false;
            return RejectReason.NONE;
        }
        return bad;
    }

    private boolean jump(double x0, double y0, double h0, long ns0, double x1, double y1, double h1, long ns1) {
        double dt = Math.max(MIN_DT_S, (ns1 - ns0) * 1e-9);
        double dx = x1 - x0;
        double dy = y1 - y0;
        double limit = view.getDouble(slotJumpK) * topSpeedMps * dt + view.getDouble(slotJumpMargin);
        if (dx * dx + dy * dy > limit * limit) {
            return true;
        }
        double maxTurn = Math.toRadians(view.getDouble(slotMaxTurn));
        return Math.abs(Angles.error(h0, h1)) > maxTurn * dt;
    }

    private void take(OdometryInputs raw, LoopContext ctx) {
        haveGood = true;
        goodX = raw.xMm * 0.001;
        goodY = raw.yMm * 0.001;
        goodH = raw.headingRad;
        goodVx = raw.vxMmPerS * 0.001;
        goodVy = raw.vyMmPerS * 0.001;
        goodOmega = raw.omegaRadPerS;
        goodNs = raw.sampleNs;
    }

    private void gyroOnly(OdometryInputs raw, Out out) {
        int ticks = count(view, slotStillTicks);
        if (!gyroOnlyArmed || Math.abs(raw.xPodTicks - gyroOnlyXTicks) > ticks
                || Math.abs(raw.yPodTicks - gyroOnlyYTicks) > ticks) {
            armGyroOnly(raw);
            return;
        }
        double turn = Math.abs(Angles.error(gyroOnlyH, raw.headingRad));
        if (turn > Math.toRadians(view.getDouble(slotStillTurn))) {
            out.gyroOnlyTurn = true;
            armGyroOnly(raw);
        } else if ((raw.sampleNs - gyroOnlyNs) * 1e-9 >= GYRO_ONLY_WINDOW_S) {
            armGyroOnly(raw);
        }
    }

    private void armGyroOnly(OdometryInputs raw) {
        gyroOnlyArmed = true;
        gyroOnlyNs = raw.sampleNs;
        gyroOnlyXTicks = raw.xPodTicks;
        gyroOnlyYTicks = raw.yPodTicks;
        gyroOnlyH = raw.headingRad;
    }

    private void count(boolean refused) {
        window[windowIndex] = refused;
        windowIndex = (windowIndex + 1) % MAX_WINDOW_LOOPS;
        inARow = refused ? inARow + 1 : 0;
        int n = Math.max(1, Math.min(MAX_WINDOW_LOOPS, count(view, slotWindowLoops)));
        windowCount = 0;
        for (int i = 1; i <= n; i++) {
            if (window[(windowIndex - i + MAX_WINDOW_LOOPS) % MAX_WINDOW_LOOPS]) {
                windowCount++;
            }
        }
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** The slot of {@code name} (setup only); a missing tunable is a build error, not a silent default. */
    static int slot(TuningView v, String name) {
        int s = v.slotOf(name, 0);
        if (s < 0) {
            throw new IllegalStateException("SPIN guard: tunable " + name + " is missing from the tuning view");
        }
        return s;
    }

    /**
     * A whole-number tunable read through {@link TuningView#getDouble}: the shadow holds an {@code int} or {@code boolean}
     * slot as its raw value, a {@code double} slot as its bits, so both decode here (no tunable is a denormal double).
     */
    static int count(TuningView v, int slot) {
        double d = v.getDouble(slot);
        long bits = Double.doubleToRawLongBits(d);
        if (bits >= Integer.MIN_VALUE && bits <= Integer.MAX_VALUE) {
            return (int) bits;
        }
        return (int) Math.round(d);
    }
}
