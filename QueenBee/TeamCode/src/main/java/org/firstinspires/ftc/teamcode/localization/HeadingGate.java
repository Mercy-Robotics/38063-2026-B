package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The heading sanity check before the first AUTO path: refuse to spin. Six conditions must hold; the first that fails is
 * the reason. A fail holds the drive while it lasts, and one that lasts {@code GATE_RETRY_S} latches the hold for the rest
 * of AUTO. It only ever holds: it never asks for a turn.
 */
public final class HeadingGate {
    /** Measured turn rate with zero drive power over this fails the gate. */
    private static final double GATE_TURN_AT_REST_DPS = 2.0;
    /** Pinpoint heading against the start heading. */
    private static final double GATE_HEADING_RAD = Math.toRadians(5.0);
    /** IMU heading change against the Pinpoint since the seed. */
    private static final double GATE_IMU_RAD = Math.toRadians(3.0);
    /** Tag heading against the fused heading. */
    private static final double GATE_TAG_RAD = Math.toRadians(4.0);
    /** A failed gate is re-checked this long, then holds for the rest of AUTO. */
    private static final double GATE_RETRY_S = 2.0;
    /** Pinpoint READY and accepted this many loops before a path. */
    private static final int GATE_ODOM_LOOPS = 10;

    /** What the gate reads this loop, filled in place by the caller. */
    public static final class In {
        public boolean odomAccepted;
        public GyroState gyro = GyroState.WAITING_STILL;
        /** Every drive power is exactly 0 this loop. */
        public boolean drivePowerZero;
        public double turnRateRadPerS;
        /** The heading the path would start from and the chosen start heading (frame F). */
        public double headingRad;
        public double startHeadingRad;
        /** The hub IMU is healthy, and the heading changes since the seed from the IMU and the Pinpoint. */
        public boolean imuHealthy;
        public double imuChangeSinceSeedRad;
        public double pinpointChangeSinceSeedRad;
        /** A tag fix was accepted since START (or in the last 2 s of INIT), its heading, and the fused heading. */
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
    }

    private final In in = new In();
    private final Out out = new Out();

    private int odomRun;
    private boolean failing;
    private double failStartS;
    private boolean latched;
    private RejectReason latchedReason = RejectReason.NONE;

    public In in() {
        return in;
    }

    public Out out() {
        return out;
    }

    public void reset() {
        odomRun = 0;
        failing = false;
        latched = false;
        latchedReason = RejectReason.NONE;
    }

    /** Counts the accepted-odometry run; call on every loop (INIT too), so the run has its history at START. */
    public void observe(boolean odomAccepted) {
        odomRun = odomAccepted ? odomRun + 1 : 0;
    }

    /** Checks {@link #in()}, after {@link #observe}; true when a path may start. */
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
            if (failing && ctx.tS - failStartS + 1e-9 >= GATE_RETRY_S) {
                latched = true;
                latchedReason = r;
                sig.latchHold(r);
            }
        }
        out.pass = pass;
        out.hold = !pass;
        out.latched = latched;
        out.reason = r;
        if (!pass) {
            sig.tripReason = r;
        }
        return pass;
    }

    private RejectReason firstFail() {
        if (odomRun < GATE_ODOM_LOOPS) {
            return RejectReason.GATE_ODOM;
        }
        if (!in.gyro.allowsAuto()) {
            return RejectReason.GATE_GYRO;
        }
        if (in.drivePowerZero && Math.abs(in.turnRateRadPerS) >= Math.toRadians(GATE_TURN_AT_REST_DPS)) {
            return RejectReason.GATE_TURNING_AT_REST;
        }
        if (Angles.distance(in.headingRad, in.startHeadingRad) > GATE_HEADING_RAD) {
            return RejectReason.GATE_HEADING_OFF;
        }
        if (in.imuHealthy && Math.abs(in.imuChangeSinceSeedRad - in.pinpointChangeSinceSeedRad) > GATE_IMU_RAD) {
            return RejectReason.GATE_IMU_DISAGREE;
        }
        if (in.tagFixValid && Angles.distance(in.tagHeadingRad, in.fusedHeadingRad) > GATE_TAG_RAD) {
            return RejectReason.GATE_TAG_DISAGREE;
        }
        return RejectReason.NONE;
    }
}
