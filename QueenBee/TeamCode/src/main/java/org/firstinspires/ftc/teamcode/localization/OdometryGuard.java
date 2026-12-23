package org.firstinspires.ftc.teamcode.localization;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The odometry guard: every Pinpoint reading passes here before history, health, the estimator, or Pedro see it. A refused
 * reading holds the last good pose.
 * <p>
 * A zero or a jump is a reset candidate. It becomes a confirmed reset only when {@code ODOM_RESET_CONFIRM} READY readings
 * in a row agree at the new pose; a single (0, 0, 0) is a failed read. A {@code resetCount} change with no jump is confirmed
 * after as many clean readings, so the offset is always re-taken.
 */
public final class OdometryGuard {
    /** Turns faster than this are ODOM_JUMP. */
    private static final double ODOM_MAX_TURN_DPS = 540.0; // MEASURE
    /** Refusals in the last ODOM_FAULT_WINDOW_LOOPS loops that trip ODOM_UNRELIABLE. */
    private static final int ODOM_FAULT_WINDOW = 6;
    /** Pods may move at most this in the still window. */
    private static final int GYRO_STILL_TICKS = 8;
    /** Turns under this count as still. */
    private static final double STILL_TURN_RAD = Math.toRadians(2.0);
    /** A move over this times top speed times dt (plus the margin) is a jump. */
    private static final double ODOM_JUMP_SPEED_K = 1.5;
    /** Fixed part of the jump test. */
    private static final double ODOM_JUMP_MARGIN_M = 0.05;
    /** Refusals in a row that trip ODOM_UNRELIABLE. */
    private static final int ODOM_FAULT_RUN = 5;
    /** Loops in the fault window. */
    private static final int ODOM_FAULT_WINDOW_LOOPS = 20;
    /** Agreeing READY readings at a new pose before a jump counts as a reset. */
    private static final int ODOM_RESET_CONFIRM = 3;

    /** The gyro-only turn window (s). */
    public static final double GYRO_ONLY_WINDOW_S = 1.0;
    /** The shortest time step the jump rule uses (s): two reads in the same instant may still differ by noise. */
    public static final double MIN_DT_S = 0.002;

    /** One loop's verdict, filled in place. */
    public static final class Out {
        /** The reading passed every check (also true on the loop a reset is confirmed). */
        public boolean accepted;
        /** Why it was refused; NONE when accepted. */
        public RejectReason reason = RejectReason.NONE;
        /** The accepted reading, or the held last good one (Pinpoint frame). */
        public double xM;
        public double yM;
        public double headingRad;
        /** The accepted reading's velocities, or 0 while held. */
        public double vxMps;
        public double vyMps;
        public double omegaRadPerS;
        /** A reset was confirmed on this loop. */
        public boolean resetConfirmed;
        /** A reset or recalibrate write landed and is not confirmed yet. */
        public boolean resetExpected;
        /** A reset candidate is being confirmed (its readings are refused while they count). */
        public boolean confirming;
        /** Too many refusals: ODOM_UNRELIABLE. */
        public boolean unreliable;
        /** The heading changed with still pods on this loop: evidence of a gyro fault, never a refusal. */
        public boolean gyroOnlyTurn;
    }

    private final Out out = new Out();
    private final double topSpeedMps;

    private final boolean[] window = new boolean[ODOM_FAULT_WINDOW_LOOPS];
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

    private int candidateReads;
    private double candX;
    private double candY;
    private double candH;
    private long candNs;

    private boolean haveResetCount;
    private int lastResetCount;
    private boolean resetExpected;
    private int expectedReads;

    private boolean gyroOnlyArmed;
    private long gyroOnlyNs;
    private int gyroOnlyXTicks;
    private int gyroOnlyYTicks;
    private double gyroOnlyH;

    /** A guard with the CAD-fed top speed. */
    public OdometryGuard() {
        this(QbConfig.Drive.FREE_SPEED_MPS);
    }

    public OdometryGuard(double topSpeedMps) {
        this.topSpeedMps = topSpeedMps;
    }

    public void reset() {
        Arrays.fill(window, false);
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

    public Out out() {
        return out;
    }

    /** Judges one reading, fills {@link #out()}, and writes the odometry fields and events of {@code sig}. */
    public boolean accept(OdometryInputs raw, LoopContext ctx, LocSignals sig) {
        out.resetConfirmed = false;
        out.gyroOnlyTurn = false;

        if (!haveResetCount) {
            haveResetCount = true;
            lastResetCount = raw.resetCount;
        } else if (raw.resetCount != lastResetCount) {
            lastResetCount = raw.resetCount;
            resetExpected = true;
            expectedReads = 0;
        }

        RejectReason r = judge(raw);
        boolean ok = r == RejectReason.NONE;
        if (ok && resetExpected && !out.resetConfirmed && candidateReads == 0) {
            // A landed write with no jump (a recalibrate, or a reset at the old pose).
            expectedReads++;
            if (expectedReads >= ODOM_RESET_CONFIRM) {
                out.resetConfirmed = true;
                resetExpected = false;
            }
        }
        if (ok) {
            take(raw);
            gyroOnly(raw);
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
        boolean unreliable = inARow >= ODOM_FAULT_RUN || windowCount >= ODOM_FAULT_WINDOW;
        out.unreliable = unreliable;
        publish(sig, unreliable && !wasUnreliable);
        wasUnreliable = unreliable;
        return ok;
    }

    private void publish(LocSignals sig, boolean unreliableEvent) {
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
        if (unreliableEvent) {
            sig.raise(LocSignals.EVT_ODOM_UNRELIABLE);
            sig.tripReason = RejectReason.ODOM_UNRELIABLE;
        }
    }

    private RejectReason judge(OdometryInputs raw) {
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
        if (candidateReads >= ODOM_RESET_CONFIRM) {
            candidateReads = 0;
            out.resetConfirmed = true;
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
        double limit = ODOM_JUMP_SPEED_K * topSpeedMps * dt + ODOM_JUMP_MARGIN_M;
        if (dx * dx + dy * dy > limit * limit) {
            return true;
        }
        return Math.abs(Angles.error(h0, h1)) > Math.toRadians(ODOM_MAX_TURN_DPS) * dt;
    }

    private void take(OdometryInputs raw) {
        haveGood = true;
        goodX = raw.xMm * 0.001;
        goodY = raw.yMm * 0.001;
        goodH = raw.headingRad;
        goodVx = raw.vxMmPerS * 0.001;
        goodVy = raw.vyMmPerS * 0.001;
        goodOmega = raw.omegaRadPerS;
        goodNs = raw.sampleNs;
    }

    private void gyroOnly(OdometryInputs raw) {
        if (!gyroOnlyArmed || Math.abs(raw.xPodTicks - gyroOnlyXTicks) > GYRO_STILL_TICKS
                || Math.abs(raw.yPodTicks - gyroOnlyYTicks) > GYRO_STILL_TICKS) {
            armGyroOnly(raw);
            return;
        }
        double turn = Math.abs(Angles.error(gyroOnlyH, raw.headingRad));
        if (turn > STILL_TURN_RAD) {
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
        inARow = refused ? inARow + 1 : 0;
        if (window[windowIndex]) {
            windowCount--;
        }
        if (refused) {
            windowCount++;
        }
        window[windowIndex] = refused;
        windowIndex = (windowIndex + 1) % window.length;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
