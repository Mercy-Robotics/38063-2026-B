package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * START: read first, re-assert the pose, then move (LOCALIZATION.md 6.6.4; AUTO-SPIN.md 6.1, causes C1, C2, C4; M1 R9).
 * {@code Robot} reads every input before step 5, so this class only ever decides from this loop's logged readings.
 * <ol>
 *   <li><b>INIT</b>: on each new {@link PoseSeed} (its {@code seq}) the odometry pose that {@link OdometryGuard} passed is
 *       saved as the seeded odometry pose; a confirmed Pinpoint reset in INIT (a gyro re-zero, {@code resetSeen}) re-takes
 *       it, because the robot did not move (the stillness rule says so).</li>
 *   <li><b>{@link #start}</b> (the START loop): drive power stays 0, no path. The start-seed request
 *       ({@link Out#request}, a {@code PoseSeed} of kind START) is re-sent ({@link Out#resend}) every loop until it is
 *       confirmed.</li>
 *   <li><b>Wait</b> while the gyro zero runs or the reading is not accepted (not READY, refused).</li>
 *   <li><b>Assert</b> on the first accepted reading within {@code Loc.START_POSE_TOL_IN} and {@code Loc.START_POSE_TOL_DEG}
 *       of the seeded odometry pose (the StarterBot's 3 in and 5 deg check, word for word); a reading farther off is
 *       re-sent, not used. If {@code OdometryInputs.resetCount} moved since START (a reset or recalibrate landed), the
 *       first accepted reading after it re-takes the offset instead (M1 R9, G4). The assert loop sets
 *       {@link Out#assertedEvent} with the reading for the {@code T} rebuild; a path may start from the <b>next</b> loop
 *       ({@link Out#pathAllowed}), and only after {@link HeadingGate} passes.</li>
 *   <li><b>Give up</b> after {@code Loc.START_ASSERT_MAX_S}: {@link RejectReason#START_POSE_NOT_SEEN} and the hold.</li>
 * </ol>
 * Pure Java, SI, no allocation after construction.
 */
public final class StartAssert {
    /** One loop's result, filled in place. */
    public static final class Out {
        public LocSignals.StartState state = LocSignals.StartState.IDLE;
        /** Re-send the start-seed request this loop (not yet confirmed). */
        public boolean resend;
        /** The start-seed request (kind START; filled at {@link #start}). */
        public final PoseSeed request = new PoseSeed();
        /** This loop: the pose was asserted ({@code START_ASSERTED}); rebuild {@code T} from {@link #odoXM} and the seed. */
        public boolean assertedEvent;
        /** The assert re-took the offset after a landed reset (M1 R9). */
        public boolean retaken;
        /** The accepted odometry reading used (Pinpoint frame, m and rad). */
        public double odoXM;
        public double odoYM;
        public double odoHeadingRad;
        /** Seconds from START to the assert (or to the give-up). */
        public double elapsedS;
        /** A path may start this loop (asserted on an earlier loop). */
        public boolean pathAllowed;
        /** Hold (START_POSE_NOT_SEEN). */
        public boolean hold;
        /** The seeded odometry pose the START reading is checked against (Pinpoint frame, m and rad). */
        public double seedOdoXM;
        public double seedOdoYM;
        public double seedOdoHeadingRad;
        public boolean seedOdoValid;
    }

    private final Out out = new Out();
    private final TuningView view;
    private final int slotMaxS;
    private final int slotTolPos;
    private final int slotTolHeading;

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

    /** An assert over this tuning view (slots looked up once here). */
    public StartAssert(TuningView view) {
        this.view = view;
        slotMaxS = OdometryGuard.slot(view, "Loc.START_ASSERT_MAX_S");
        slotTolPos = OdometryGuard.slot(view, "Loc.START_POSE_TOL_IN");
        slotTolHeading = OdometryGuard.slot(view, "Loc.START_POSE_TOL_DEG");
    }

    /** This assert's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /** A new OpMode. */
    public void reset() {
        lastSeedSeq = -1;
        seedOdoValid = false;
        state = LocSignals.StartState.IDLE;
        startPending = false;
        out.request.clear();
    }

    /**
     * START was pressed (call on the START loop, before {@link #process}). The seed is copied into the request as kind
     * START.
     */
    public void start(PoseSeed seed, LoopContext ctx) {
        state = LocSignals.StartState.WAITING;
        startPending = true;
        startS = ctx.tS;
        if (seed != null && seed.valid()) {
            out.request.set(PoseSeed.Kind.START, seed.xM, seed.yM, seed.headingRad, seed.sigmaNormalM, seed.sigmaAlongM,
                    seed.sigmaHeadingRad, seed.wallNormalRad, ctx.nowNs);
        }
    }

    /**
     * One loop (INIT and after START).
     *
     * @param odo     this loop's logged Pinpoint inputs (resetCount)
     * @param zeroing {@code GyroGuard} has a zero in flight (START waits for it)
     * @param seed    the INIT seed (its {@code seq} marks a new one)
     * @param ctx     this loop's time
     * @param sig     the guards' signals: reads the {@link OdometryGuard} fields, writes {@code startState}, the events,
     *                and the hold
     * @return true once asserted
     */
    public boolean process(OdometryInputs odo, boolean zeroing, PoseSeed seed, LoopContext ctx, LocSignals sig) {
        out.assertedEvent = false;
        out.resend = false;
        out.retaken = false;
        boolean accepted = sig.odomAccepted;

        if (state == LocSignals.StartState.IDLE) {
            if (seed != null && seed.valid() && seed.seq != lastSeedSeq && accepted) {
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
                out.odoYM = sig.odomYM;
                out.odoHeadingRad = sig.odomHeadingRad;
                takeSeedOdo(sig);
                sig.raise(LocSignals.EVT_START_ASSERTED);
            } else if (out.elapsedS + 1e-9 >= view.getDouble(slotMaxS)) {
                state = LocSignals.StartState.NOT_SEEN;
                sig.raise(LocSignals.EVT_START_POSE_NOT_SEEN);
                sig.tripReason = RejectReason.START_POSE_NOT_SEEN;
                sig.latchHold(RejectReason.START_POSE_NOT_SEEN);
            } else {
                out.resend = true;
            }
        }

        out.state = state;
        out.pathAllowed = state == LocSignals.StartState.ASSERTED && ctx.loopIndex > assertLoop;
        out.hold = state == LocSignals.StartState.NOT_SEEN;
        out.seedOdoXM = seedOdoX;
        out.seedOdoYM = seedOdoY;
        out.seedOdoHeadingRad = seedOdoH;
        out.seedOdoValid = seedOdoValid;
        sig.startState = state;
        return state == LocSignals.StartState.ASSERTED;
    }

    private boolean near(LocSignals sig) {
        double dx = sig.odomXM - seedOdoX;
        double dy = sig.odomYM - seedOdoY;
        double tol = view.getDouble(slotTolPos) * GyroGuard.M_PER_INCH;
        return dx * dx + dy * dy <= tol * tol
                && Math.abs(Angles.error(seedOdoH, sig.odomHeadingRad)) <= Math.toRadians(view.getDouble(slotTolHeading));
    }

    private void takeSeedOdo(LocSignals sig) {
        seedOdoValid = true;
        seedOdoX = sig.odomXM;
        seedOdoY = sig.odomYM;
        seedOdoH = sig.odomHeadingRad;
    }
}
