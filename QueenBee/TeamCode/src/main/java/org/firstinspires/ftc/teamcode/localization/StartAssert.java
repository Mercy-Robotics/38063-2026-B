package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * START: read first, re-assert the pose, then move. In INIT it remembers the odometry pose at the seed (re-taken after a
 * gyro re-zero, because the robot did not move). At START the first accepted reading near that pose asserts it; if a reset
 * landed since START, or no seed pose is known, the reading re-takes the offset instead. A path may start from the next
 * loop. With no such reading in {@code START_ASSERT_MAX_S}, AUTO holds.
 */
public final class StartAssert {
    /** No clean, matching reading this long after START is START_POSE_NOT_SEEN. */
    private static final double START_ASSERT_MAX_S = 0.5;
    /** A START reading this close to the seed passes. */
    private static final double START_POSE_TOL_M = 3.0 * QbLocalizer.INCH_M;
    /** A START heading this close to the seed passes. */
    private static final double START_POSE_TOL_RAD = Math.toRadians(5.0);

    /** One loop's result, filled in place. */
    public static final class Out {
        /** The start seed is not yet confirmed this loop. */
        public boolean resend;
        /** The start seed (kind START; filled at {@link #start}). */
        public final PoseSeed request = new PoseSeed();
        /** This loop: the pose was asserted. */
        public boolean assertedEvent;
        /** The assert re-took the offset: rebuild {@code T} from the seed. */
        public boolean retaken;
        /** The accepted odometry x used (Pinpoint frame). */
        public double odoXM;
        /** Seconds from START to the assert (or to the give-up). */
        public double elapsedS;
        /** A path may start this loop (asserted on an earlier loop). */
        public boolean pathAllowed;
        /** Hold: the start pose was not seen. */
        public boolean hold;
        /** The seeded odometry x the START reading is checked against (Pinpoint frame). */
        public double seedOdoXM;
        public boolean seedOdoValid;
    }

    private final Out out = new Out();

    private int lastSeedSeq = -1;
    private boolean seedOdoValid;
    private double seedOdoX;
    private double seedOdoY;
    private double seedOdoH;

    private LocSignals.StartState state = LocSignals.StartState.IDLE;
    private boolean startPending;
    private double startS;
    private int startResetCount;
    private long assertLoop;

    public Out out() {
        return out;
    }

    public void reset() {
        lastSeedSeq = -1;
        seedOdoValid = false;
        state = LocSignals.StartState.IDLE;
        startPending = false;
        out.request.clear();
    }

    /** START was pressed: call on the START loop, before {@link #process}. */
    public void start(PoseSeed seed, LoopContext ctx) {
        state = LocSignals.StartState.WAITING;
        startPending = true;
        startS = ctx.tS;
        if (seed.valid()) {
            out.request.set(PoseSeed.Kind.START, seed.xM, seed.yM, seed.headingRad, seed.sigmaNormalM, seed.sigmaAlongM,
                    seed.sigmaHeadingRad, seed.wallNormalRad, ctx.nowNs);
        }
    }

    /**
     * One loop (INIT and after START); true once asserted.
     *
     * @param zeroing a gyro zero is in flight (START waits for it)
     */
    public boolean process(OdometryInputs odo, boolean zeroing, PoseSeed seed, LoopContext ctx, LocSignals sig) {
        out.assertedEvent = false;
        out.resend = false;
        out.retaken = false;
        boolean accepted = sig.odomAccepted;

        if (state == LocSignals.StartState.IDLE) {
            if (seed.valid() && seed.seq != lastSeedSeq && accepted) {
                lastSeedSeq = seed.seq;
                takeSeedOdo(sig);
            } else if (seedOdoValid && sig.resetSeen && accepted) {
                takeSeedOdo(sig); // a re-zero in INIT: the robot did not move, the odometry frame did
            }
        } else if (startPending) {
            startPending = false;
            startResetCount = odo.resetCount;
        }

        if (state == LocSignals.StartState.WAITING) {
            out.elapsedS = ctx.tS - startS;
            boolean reset = odo.resetCount != startResetCount;
            if (!zeroing && accepted && (reset || !seedOdoValid || near(sig))) {
                state = LocSignals.StartState.ASSERTED;
                assertLoop = ctx.loopIndex;
                out.assertedEvent = true;
                out.retaken = reset || !seedOdoValid;
                out.odoXM = sig.odomXM;
                takeSeedOdo(sig);
                sig.raise(LocSignals.EVT_START_ASSERTED);
            } else if (out.elapsedS + 1e-9 >= START_ASSERT_MAX_S) {
                state = LocSignals.StartState.NOT_SEEN;
                sig.raise(LocSignals.EVT_START_POSE_NOT_SEEN);
                sig.tripReason = RejectReason.START_POSE_NOT_SEEN;
                sig.latchHold(RejectReason.START_POSE_NOT_SEEN);
            } else {
                out.resend = true;
            }
        }

        out.pathAllowed = state == LocSignals.StartState.ASSERTED && ctx.loopIndex > assertLoop;
        out.hold = state == LocSignals.StartState.NOT_SEEN;
        out.seedOdoXM = seedOdoX;
        out.seedOdoValid = seedOdoValid;
        sig.startState = state;
        return state == LocSignals.StartState.ASSERTED;
    }

    private boolean near(LocSignals sig) {
        double dx = sig.odomXM - seedOdoX;
        double dy = sig.odomYM - seedOdoY;
        return dx * dx + dy * dy <= START_POSE_TOL_M * START_POSE_TOL_M
                && Math.abs(Angles.error(seedOdoH, sig.odomHeadingRad)) <= START_POSE_TOL_RAD;
    }

    private void takeSeedOdo(LocSignals sig) {
        seedOdoValid = true;
        seedOdoX = sig.odomXM;
        seedOdoY = sig.odomYM;
        seedOdoH = sig.odomHeadingRad;
    }
}
