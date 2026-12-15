package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The heading sanity check before the first path: refuse to spin (LOCALIZATION.md 6.6.5; README A9 and R-SPIN-1). It runs
 * on every AUTO loop from START until the first path starts, and again before every path that starts within the first 3 s
 * of AUTO. All six must hold; the first that fails is the reason:
 * <ol>
 *   <li>{@link RejectReason#GATE_ODOM}: the Pinpoint reading accepted by {@link OdometryGuard} for the last
 *       {@code Loc.GATE_ODOM_LOOPS} (10) loops.</li>
 *   <li>{@link RejectReason#GATE_GYRO}: {@link GyroState#allowsAuto()} (a still zero with a passed drift check).</li>
 *   <li>{@link RejectReason#GATE_TURNING_AT_REST}: with every drive power 0, the measured turn rate under
 *       {@code Loc.GATE_TURN_AT_REST_DPS} (a robot that turns while nothing drives it has a bad zero or is pushed).</li>
 *   <li>{@link RejectReason#GATE_HEADING_OFF}: the heading within {@code Loc.GATE_HEADING_DEG} of the chosen start
 *       heading.</li>
 *   <li>{@link RejectReason#GATE_IMU_DISAGREE}: with a healthy IMU, its heading change since the seed within
 *       {@code Loc.GATE_IMU_DEG} of the Pinpoint's.</li>
 *   <li>{@link RejectReason#GATE_TAG_DISAGREE}: with a tag fix accepted since START (or in the last 2 s of INIT), the tag
 *       heading within {@code Loc.GATE_TAG_DEG} of the fused heading.</li>
 * </ol>
 * A fail keeps the hold flag set while it fails; a fail that clears within {@code Loc.GATE_RETRY_S} of the start of the
 * failing (a NOT_READY that clears in time) releases it; a fail held that long latches the hold for the rest of AUTO
 * ({@code LocSignals.latchHold}). The output is only the hold flag and its reason: this class never asks for a turn, so
 * it can never "find" a heading by spinning. Pure Java, SI, no allocation after construction.
 */
public final class HeadingGate {

    /** What the gate reads this loop (filled in place by the caller; plain fields, no allocation). */
    public static final class In {
        /** {@link OdometryGuard} accepted this loop's reading. */
        public boolean odomAccepted;
        /** {@code GyroGuard}'s state. */
        public GyroState gyro = GyroState.WAITING_STILL;
        /** Every drive power is exactly 0 this loop. */
        public boolean drivePowerZero;
        /** The measured turn rate (rad/s; the Pinpoint's, from the accepted reading). */
        public double turnRateRadPerS;
        /** The heading the path would start from (frame F, rad) and the chosen start heading. */
        public double headingRad;
        public double startHeadingRad;
        /** The hub IMU is healthy, and the heading changes since the seed from the IMU and the Pinpoint (rad). */
        public boolean imuHealthy;
        public double imuChangeSinceSeedRad;
        public double pinpointChangeSinceSeedRad;
        /** A tag fix was accepted since START (or in the last 2 s of INIT), its heading, and the fused heading (rad). */
        public boolean tagFixValid;
        public double tagHeadingRad;
        public double fusedHeadingRad;
    }

    /** One loop's verdict, filled in place. */
    public static final class Out {
        /** Every condition held this loop. */
        public boolean pass;
        /** Hold the drive at exactly 0 (failing now, or latched). */
        public boolean hold;
        /** The hold lasts for the rest of AUTO. */
        public boolean latched;
        /** The first failing condition (NONE when passing and not latched). */
        public RejectReason reason = RejectReason.NONE;
        /** Seconds the current fail has lasted. */
        public double failingS;
    }

    private final In in = new In();
    private final Out out = new Out();
    private final TuningView view;
    private final int slotTurnAtRest;
    private final int slotHeading;
    private final int slotImu;
    private final int slotTag;
    private final int slotRetry;
    private final int slotOdomLoops;
    private final int slotEarly;

    private int odomRun;
    private boolean failing;
    private double failStartS;
    private boolean latched;
    private RejectReason latchedReason = RejectReason.NONE;

    /** A gate over this tuning view (slots looked up once here). */
    public HeadingGate(TuningView view) {
        this.view = view;
        slotTurnAtRest = OdometryGuard.slot(view, "Loc.GATE_TURN_AT_REST_DPS");
        slotHeading = OdometryGuard.slot(view, "Loc.GATE_HEADING_DEG");
        slotImu = OdometryGuard.slot(view, "Loc.GATE_IMU_DEG");
        slotTag = OdometryGuard.slot(view, "Loc.GATE_TAG_DEG");
        slotRetry = OdometryGuard.slot(view, "Loc.GATE_RETRY_S");
        slotOdomLoops = OdometryGuard.slot(view, "Loc.GATE_ODOM_LOOPS");
        slotEarly = OdometryGuard.slot(view, "Loc.GATE_EARLY_S");
    }

    /** The caller's input block (fill it, then call {@link #check}). */
    public In in() {
        return in;
    }

    /** This gate's verdict (filled in place by {@link #check}). */
    public Out out() {
        return out;
    }

    /** A new OpMode. */
    public void reset() {
        odomRun = 0;
        failing = false;
        latched = false;
        latchedReason = RejectReason.NONE;
    }

    /**
     * True when the gate must pass before a path starts: before the first path, and before every path that starts within
     * {@code Loc.GATE_EARLY_S} (3 s) of AUTO (6.6.5), and always once the hold latched. Not called yet: M3 deviation 1
     * runs the gate only before the first path, pending the user's decision (docs/m3/M3-REPORT.md, review finding 17).
     *
     * @param autoElapsedS     seconds since START
     * @param firstPathStarted a path already started this AUTO
     */
    public boolean mustCheck(double autoElapsedS, boolean firstPathStarted) {
        return !firstPathStarted || autoElapsedS < view.getDouble(slotEarly) || latched;
    }

    /**
     * Counts the accepted-odometry run; call on every loop (INIT too), so the 10-loop rule has its history at START.
     */
    public void observe(boolean odomAccepted) {
        odomRun = odomAccepted ? odomRun + 1 : 0;
    }

    /**
     * Checks the gate on this loop's {@link #in()} (call after {@link #observe}). Writes the hold to {@code sig} when it
     * latches ({@code AUTO_HOLD}) and the reason while failing.
     *
     * @return true when a path may start (every condition holds and the hold is not latched)
     */
    public boolean check(LoopContext ctx, LocSignals sig) {
        RejectReason r = latched ? latchedReason : firstFail();
        boolean pass = !latched && r == RejectReason.NONE;
        if (!latched) {
            if (pass) {
                failing = false;
            } else if (!failing) {
                failing = true;
                failStartS = ctx.tS;
            }
            if (failing && ctx.tS - failStartS + 1e-9 >= view.getDouble(slotRetry)) {
                latched = true;
                latchedReason = r;
                if (sig != null) {
                    sig.latchHold(r);
                }
            }
        }
        out.pass = pass;
        out.hold = !pass;
        out.latched = latched;
        out.reason = r;
        out.failingS = failing ? ctx.tS - failStartS : 0.0;
        if (sig != null && !pass) {
            sig.tripReason = r;
        }
        return pass;
    }

    private RejectReason firstFail() {
        if (odomRun < OdometryGuard.count(view, slotOdomLoops)) {
            return RejectReason.GATE_ODOM;
        }
        if (in.gyro == null || !in.gyro.allowsAuto()) {
            return RejectReason.GATE_GYRO;
        }
        if (in.drivePowerZero && Math.abs(in.turnRateRadPerS) >= Math.toRadians(view.getDouble(slotTurnAtRest))) {
            return RejectReason.GATE_TURNING_AT_REST;
        }
        if (Angles.distance(in.headingRad, in.startHeadingRad) > Math.toRadians(view.getDouble(slotHeading))) {
            return RejectReason.GATE_HEADING_OFF;
        }
        if (in.imuHealthy && Math.abs(in.imuChangeSinceSeedRad - in.pinpointChangeSinceSeedRad)
                > Math.toRadians(view.getDouble(slotImu))) {
            return RejectReason.GATE_IMU_DISAGREE;
        }
        if (in.tagFixValid
                && Angles.distance(in.tagHeadingRad, in.fusedHeadingRad) > Math.toRadians(view.getDouble(slotTag))) {
            return RejectReason.GATE_TAG_DISAGREE;
        }
        return RejectReason.NONE;
    }
}
