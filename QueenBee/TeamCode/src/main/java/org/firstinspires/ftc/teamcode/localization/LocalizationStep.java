package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;

/**
 * Step 5 as {@code Robot} runs it (LOCALIZATION.md 4 and 6.6; M3-PLAN.md 7 item 1, G1, G11): the auto-spin guards, then
 * {@link QbLocalizer}, then the AUTO gates, all reading only this loop's logged inputs, last loop's drive command, the
 * loop time, and the step-3 tuning view, so a replay repeats it bit for bit.
 * <ol>
 *   <li>The seed request ({@code MatchInputs.seedSeq}, from {@code Robot.seedPose}) is the INIT confirm until
 *       AutoSelector (M6) owns the right-stick hold: it seeds {@code QbLocalizer} (7.6 sigmas), arms {@link GyroGuard},
 *       takes the tilt level reference, and re-seeds {@link HeadingCheck}'s seed check.</li>
 *   <li>Guards, in the SPIN order: {@link OdometryGuard}, {@link PinpointSetup}, {@link GyroGuard}, {@link TiltWatch},
 *       {@link HeadingCheck}, {@link StartAssert} (a re-taken START seed is passed to the localizer on the same loop).</li>
 *   <li>{@link QbLocalizer#update} fills {@link #pose()}.</li>
 *   <li>The path block ({@link PoseState#pathBlocked}, any OpMode, not latched): {@code ODOM_UNRELIABLE} while the
 *       refusals go on, {@code PINPOINT_LOST}, {@code POSE_UNTRUSTED} after a loss until trust is LOCKED or COASTING
 *       (6.2), and {@code HEADING_SUSPECT} until a healthy IMU or a tag lock confirms the heading (6.6.7).</li>
 *   <li>AUTO only: {@link HeadingGate} (before the first path, and while a failed gate stands latched) and
 *       {@link SpinWatchdog}. The drive hold of {@link PoseState#driveHold} is set while the latched hold, the START wait,
 *       a failing gate, or the path block stands ({@link PoseState#holdLatched} when it lasts for the rest of AUTO: a
 *       latched trip or gate); {@link #pathStartAllowed()} says when a path may start.</li>
 * </ol>
 * The Pinpoint and IMU requests go into this class's own {@link #odometryRequests()} and {@link #imuRequests()}
 * ({@code Robot} copies them into the outputs after step 9's safe defaults). Nothing allocates after construction.
 */
public final class LocalizationStep {
    /** The 7.6 start sigmas (normal to the start wall, along it, heading). */
    private final double[] startSigmas = new double[3];

    private final TuningView view;
    private final LocSignals sig = new LocSignals();
    private final LocFrame frame = new LocFrame();
    private final PoseState pose;
    private final HiveModel hives = new HiveModel();
    private final OdometryGuard odom;
    private final PinpointSetup setup;
    private final GyroGuard gyro;
    private final TiltWatch tilt;
    private final HeadingCheck heading;
    private final StartAssert startAssert;
    private final HeadingGate gate;
    private final SpinWatchdog spin;
    private final QbLocalizer loc;
    private final OdometryOutputs odoReq = new OdometryOutputs();
    private final ImuOutputs imuReq = new ImuOutputs();
    private final PoseSeed initSeed = new PoseSeed();

    /** No other owner asks TiltWatch for a burst yet (collect legs, spill sweeps, an armed shot come in M5 and M6). */
    private static final int NO_BURST_REQUESTS = 0;
    /** How long before START an accepted FULL tag fix still counts for the 6.6.5 tag rule (s). */
    private static final double GATE_TAG_INIT_WINDOW_S = 2.0;

    private int seedSeqApplied;
    private boolean started;
    /** The zeros come from the superstructure (M5). */
    private boolean zerosOwned;
    private boolean ownTurretZeroValid;
    private double ownTurretZeroRad;
    private boolean ownLiftZeroValid;
    private long ownLiftZeroCounts;
    /** A TeleOp INIT confirm without a seed waits for the next step 5. */
    private boolean confirmPending;
    /** The INIT confirm asked for the tilt level reference; it is taken on the next still window. */
    private boolean tiltRefPending;
    private long startNs;
    private boolean odomHolding;
    private boolean resumeNeedsTrust;
    private boolean lastSuspect;
    private boolean suspectConfirmed;
    private boolean haveTagFix;
    private long tagFixNs;
    private double tagFixHeadingRad;
    private double tagFixPredHeadingRad;
    private boolean lastResetExpected;
    private boolean lastBlockHold;
    private boolean auto;
    private boolean running;
    private boolean firstPathStarted;
    private boolean gateChecked;
    private boolean pathStartAllowed = true;

    /**
     * @param view the step-3 tuning view ({@code Robot}'s {@code TuningShadow})
     * @param pose the state to fill each loop ({@code RobotState.loc})
     */
    public LocalizationStep(TuningView view, PoseState pose) {
        this.view = view;
        this.pose = pose;
        odom = new OdometryGuard(view);
        setup = new PinpointSetup(view);
        gyro = new GyroGuard(view);
        tilt = new TiltWatch(view);
        heading = new HeadingCheck(view);
        startAssert = new StartAssert(view);
        gate = new HeadingGate(view);
        spin = new SpinWatchdog(view);
        loc = new QbLocalizer(view);
        ContactAnchors.startSigmas(startSigmas);
        frame.signals = sig;
        frame.hives = hives;
        frame.tuning = view;
        reset();
    }

    /** A new OpMode: every guard, the localizer, the signals, and the pose back to their start state. */
    public void reset() {
        confirmPending = false;
        tiltRefPending = false;
        sig.reset();
        hives.reset();
        odom.reset();
        setup.restart();
        gyro.reset();
        tilt.reset();
        heading.reset();
        startAssert.reset();
        gate.reset();
        spin.reset();
        loc.reset();
        pose.reset();
        initSeed.clear();
        seedSeqApplied = 0;
        started = false;
        startNs = 0L;
        odomHolding = false;
        resumeNeedsTrust = false;
        lastSuspect = false;
        suspectConfirmed = false;
        haveTagFix = false;
        tagFixNs = 0L;
        tagFixHeadingRad = 0.0;
        tagFixPredHeadingRad = 0.0;
        lastResetExpected = false;
        lastBlockHold = false;
        firstPathStarted = false;
        gateChecked = false;
        pathStartAllowed = true;
    }

    /**
     * One loop of step 5.
     *
     * @param in            this loop's logged inputs
     * @param lastDrive     last loop's drive command (step 5 runs before step 9 clears it)
     * @param following     the drive step was following a path on the last loop
     * @param headingErrRad the drive's heading error on the last loop (0 when idle; {@link SpinWatchdog} rule 1)
     * @param pathTurnRadPerS the turn rate the path asked for on the last loop ({@link SpinWatchdog} rule 2)
     * @param ctx           this loop's time
     */
    public void update(Inputs in, DriveOutputs lastDrive, boolean following, double headingErrRad,
                       double pathTurnRadPerS, LoopContext ctx) {
        MatchInputs m = in.match;
        OdometryInputs o = in.odometry;
        ImuInputs imu = in.imu;
        running = m.phase == MatchInputs.Phase.RUNNING;
        auto = m.opModeKind == MatchInputs.Kind.AUTO;
        sig.beginLoop();
        odoReq.safe();
        imuReq.safe();

        // the seed request: the INIT confirm (and any later seed request)
        if (m.seedSeq != seedSeqApplied) {
            seedSeqApplied = m.seedSeq;
            if (m.seedSeq != 0) {
                initSeed.set(PoseSeed.Kind.INIT_CONFIRM, m.seedXM, m.seedYM, m.seedHeadingRad, startSigmas[0],
                        startSigmas[1], startSigmas[2], nearestWallNormalRad(m.seedXM, m.seedYM), ctx.nowNs);
                loc.seed(initSeed);
                gyro.initConfirm();
                tiltRefPending = true; // taken on the gyro guard's still window (AUTO-SPIN: only when still)
                heading.setSeed();
            }
        }
        // the TeleOp INIT confirm with no start pose (M5-PLAN.md G24): arms the still-only gyro zero, seeds nothing
        if (confirmPending) {
            confirmPending = false;
            if (!running) {
                gyro.initConfirm();
                tiltRefPending = true;
            }
        }
        // START: nothing is zeroed after it (6.6.1); AUTO re-asserts the start pose (6.6.4)
        boolean startLoop = running && !started;
        if (startLoop) {
            started = true;
            startNs = ctx.nowNs;
            gyro.start();
            if (auto) {
                startAssert.start(initSeed, ctx);
            }
        }

        // --- the guards (SPIN order)
        odom.accept(o, ctx, sig);
        setup.process(o, gyro, ctx, odoReq, sig);
        gyro.process(o, imu, heading.imuHealthy(), lastDrive == null || lastDrive.isZero(), ctx, odoReq, sig);
        // the tilt level reference waits for the same still window as the gyro zero (M5 review m8); a confirm that
        // never saw a still window before START takes it at START (the robot stands on its start tile)
        if (tiltRefPending && imu.connected && (gyro.stillNow() || startLoop)) {
            tilt.setLevelReference(imu.pitchRad, imu.rollRad);
            tiltRefPending = false;
        }
        boolean bump = tilt.bump(o, sig.odomAccepted);
        tilt.process(imu, bump, NO_BURST_REQUESTS, ctx, sig);
        // After START a Pinpoint reset (expected after a zero request, or confirmed) moves the Pinpoint heading without a
        // turn, and T absorbs it: the heading check re-bases on it instead of counting the step (6.2, 6.6.7). Before
        // START the step is kept: the START assert rebuilds T from the raw reading (6.6.4), so an INIT reset after the
        // robot was turned is exactly what the 6.6.5 IMU rule must see (race R3).
        boolean resetExpected = odom.out().resetExpected;
        boolean rebase = started && (sig.resetSeen || resetExpected || lastResetExpected);
        lastResetExpected = resetExpected;
        heading.process(sig.odomHeadingRad, sig.odomAccepted, rebase, loc.rangeLayer().offsetHeadingRad(), imu,
                running, auto, ctx, sig);
        startAssert.process(o, gyro.zeroInProgress(), initSeed, ctx, sig);
        StartAssert.Out sa = startAssert.out();
        if (sa.assertedEvent) {
            heading.setSeed();
            if (sa.retaken) {
                loc.seed(sa.request); // a reset landed since the seed: rebuild T from the START seed (6.6.4)
            }
        }
        // G11, 6.6.3: ODOM_UNRELIABLE stops the path with zero power while the refusals go on, and the path resumes once
        // the guard counts the link reliable again (6.2: a 0.3 s loss is a coast, not the end of AUTO). It starts only on
        // a refused reading (the window of a zero that just ended is not a fault), and not while START waits for its
        // clean reading (6.6.4 owns that wait and its 0.5 s give-up: a PLAY during a zero is CALIBRATING).
        // Outside AUTO, PedroBridge's own untrusted-pose stop covers it (6.6.3).
        if (auto && running && sig.odomUnreliable && !sig.odomAccepted
                && sig.startState != LocSignals.StartState.WAITING && sig.startState != LocSignals.StartState.IDLE) {
            odomHolding = true;
        } else if (!sig.odomUnreliable || !auto || !running) {
            odomHolding = false;
        }

        // --- the localizer
        frame.odometry = o;
        frame.imu = imu;
        frame.turret = in.turret;
        frame.lift = in.lift;
        frame.walls = in.walls;
        frame.limelight = in.limelight;
        frame.match = m;
        frame.ehLost = in.hub.ehLink != HubInputs.Link.LINK_OK;
        // TurretZero and LiftMachine own the zero flags (M5, through setMechanismZeros after step 9, so this loop reads
        // last loop's zeros); with no superstructure wired the turret is taken to start on its stop (raw count 0) and the
        // lift on its lower stop, as M1 does.
        if (zerosOwned) {
            frame.turretZeroValid = in.turret.connected && ownTurretZeroValid;
            frame.liftZeroKnown = in.lift.connected && ownLiftZeroValid;
            loc.setMechanismZeros(ownTurretZeroRad, ownLiftZeroCounts);
        } else {
            frame.turretZeroValid = in.turret.connected;
            frame.liftZeroKnown = in.lift.connected;
        }
        frame.drive = lastDrive;
        frame.ctx = ctx;
        loc.setPedroFollowing(following);
        loc.update(frame, pose);

        // --- the path block (6.2, 6.6.7): not latched; in AUTO it is a drive hold, in TeleOp PedroBridge refuses paths
        boolean lost = loc.pinpointLost();
        if (lost) {
            resumeNeedsTrust = true; // 6.2: after PINPOINT_BACK, paths resume only at LOCKED or COASTING
        } else if (resumeNeedsTrust && pose.trust.pathsAllowed()) {
            resumeNeedsTrust = false;
        }
        TagUpdate.Out t = loc.tagOut();
        boolean fullFix = t.accepted && t.mode == TagSolver.Mode.FULL && !t.demoted;
        if (pose.headingSuspect && (!lastSuspect || sig.resetSeen || sig.raised(LocSignals.EVT_PINPOINT_BACK))) {
            suspectConfirmed = false; // a new SUSPECT (or a new re-seed while SUSPECT) needs a new confirmation
        }
        if (sig.raised(LocSignals.EVT_PINPOINT_BACK)) {
            heading.restartHistory(); // the re-seed: the IMU's turn during the loss is not a disagreement
        }
        if (pose.headingSuspect && !suspectConfirmed) {
            suspectConfirmed = heading.confirmsHeading() || fullFix; // a healthy-IMU seed check, or a tag lock
        }
        lastSuspect = pose.headingSuspect;
        RejectReason block = RejectReason.NONE;
        if (odomHolding) {
            block = RejectReason.ODOM_UNRELIABLE;
        } else if (lost) {
            block = RejectReason.PINPOINT_LOST;
        } else if (resumeNeedsTrust) {
            block = RejectReason.POSE_UNTRUSTED;
        } else if (pose.headingSuspect && !suspectConfirmed) {
            block = RejectReason.HEADING_SUSPECT;
        }
        pose.setPathBlock(running && block != RejectReason.NONE, block);

        // --- the AUTO gates
        gate.observe(sig.odomAccepted);
        if (following) {
            firstPathStarted = true;
        }
        if (fullFix) {
            // 6.6.5 tag rule: the last FULL fix, its solved heading against the heading it was predicted at (before
            // the frame's own update)
            haveTagFix = true;
            tagFixNs = t.captureNs;
            tagFixHeadingRad = t.hRad;
            tagFixPredHeadingRad = t.predHRad;
        }
        boolean gateHold = false;
        RejectReason gateReason = RejectReason.NONE;
        gateChecked = false;
        if (auto && running) {
            // From START until the first path starts (and while a failed gate stands latched). The 6.6.5 re-check before
            // a later path inside the first 3 s is not run: between legs the start-heading and turning-at-rest rules do
            // not hold (the robot turns to the next leg and slows with zero power); HeadingCheck and SpinWatchdog cover
            // those paths (docs/m3/M3-REPORT.md).
            if (!firstPathStarted || gate.out().latched) {
                HeadingGate.In g = gate.in();
                HeadingCheck.Out hc = heading.out();
                g.odomAccepted = sig.odomAccepted;
                g.gyro = sig.gyroState;
                g.drivePowerZero = lastDrive == null || lastDrive.isZero();
                g.turnRateRadPerS = odom.out().omegaRadPerS;
                g.headingRad = pose.headingRad;
                g.startHeadingRad = initSeed.valid() ? initSeed.headingRad : pose.headingRad;
                g.imuHealthy = heading.imuHealthy() && hc.seedValid;
                g.imuChangeSinceSeedRad = hc.imuSinceSeedRad;
                g.pinpointChangeSinceSeedRad = hc.pinpointSinceSeedRad;
                // a FULL fix accepted since START, or in the last 2 s of INIT
                g.tagFixValid = haveTagFix
                        && (tagFixNs - startNs) * 1e-9 >= -GATE_TAG_INIT_WINDOW_S;
                g.tagHeadingRad = tagFixHeadingRad;
                g.fusedHeadingRad = tagFixPredHeadingRad;
                gate.check(ctx, sig);
                gateChecked = true;
                gateHold = gate.out().hold;
                gateReason = gate.out().reason;
            }
            double speed = Math.sqrt(pose.vxMps * pose.vxMps + pose.vyMps * pose.vyMps);
            spin.process(lastDrive, headingErrRad, pathTurnRadPerS, speed, imu, heading.imuHealthy(), true, ctx, sig);
        }

        // --- the hold (G11) and the path-start permit
        boolean waiting = auto && running && sig.startState == LocSignals.StartState.WAITING;
        boolean blocked = auto && pose.pathBlocked;
        boolean hold = auto && running && (sig.hold || waiting || gateHold || blocked);
        RejectReason why = sig.hold ? sig.holdReason
                : gateHold ? gateReason
                : waiting ? RejectReason.START_WAITING
                : pose.pathBlockReason;
        if (blocked && running && !lastBlockHold) {
            sig.raise(LocSignals.EVT_AUTO_HOLD);
        }
        lastBlockHold = blocked && running;
        pose.setHold(hold, why);
        pose.holdLatched = hold && (sig.hold || gate.out().latched);
        pathStartAllowed = !auto || !running || (sa.pathAllowed && !hold);

        // --- the requests (Robot copies them after step 9)
        imuReq.requestReinit = heading.out().wantReinit;
        // the fast slot also while a SUSPECT heading waits for the IMU to confirm it (6.6.7)
        imuReq.fastHeading = sig.fastHeadingWanted || (auto && running)
                || pose.pathBlockReason == RejectReason.HEADING_SUSPECT;
        imuReq.burstRequested = tilt.burstWanted();
    }

    /** The inward normal of the field wall nearest to (x, y), frame F (the start wall of the 7.6 seed). */
    static double nearestWallNormalRad(double xM, double yM) {
        double s = FieldConfig.FIELD_SIZE_M;
        double dx0 = xM;
        double dx1 = s - xM;
        double dy0 = yM;
        double dy1 = s - yM;
        double min = Math.min(Math.min(dx0, dx1), Math.min(dy0, dy1));
        if (min == dx0) {
            return 0.0;
        } else if (min == dx1) {
            return Math.PI;
        } else if (min == dy0) {
            return 0.5 * Math.PI;
        }
        return -0.5 * Math.PI;
    }

    // ------------------------------------------------------------------------------------------------ views

    /** The filled pose ({@code RobotState.loc}). */
    public PoseState pose() {
        return pose;
    }

    /** The guards' signals of this loop. */
    public LocSignals signals() {
        return sig;
    }

    public QbLocalizer localizer() {
        return loc;
    }

    public OdometryGuard odometryGuard() {
        return odom;
    }

    public PinpointSetup pinpointSetup() {
        return setup;
    }

    /**
     * The superstructure's turret and lift zeros (M5; {@code SuperState}'s "zeros for localization", closes M3 S13). Robot
     * calls it after step 9, so step 5 uses last loop's zeros. Once called, the zero flags come from here, never from
     * the M1 "started on the stops" stand-in.
     */
    public void setMechanismZeros(boolean turretZeroValid, double turretZeroRad, boolean liftZeroValid,
                                  long liftZeroCounts) {
        zerosOwned = true;
        ownTurretZeroValid = turretZeroValid;
        ownTurretZeroRad = turretZeroRad;
        ownLiftZeroValid = liftZeroValid;
        ownLiftZeroCounts = liftZeroCounts;
    }

    /**
     * The TeleOp INIT confirm with no start pose to seed (the right stick 1 s hands-off hold, M5-PLAN.md G24): the next
     * step 5 arms {@link GyroGuard} (zero only on a still second) and takes the tilt level reference; nothing is seeded.
     * Ignored after START. A confirm with a start pose goes through {@code Robot.seedPose} instead (it arms the gyro too).
     * Robot calls it from step 7's requests, which come from logged inputs, so replay arms on the same loop.
     */
    public void initConfirm() {
        confirmPending = true;
    }

    public GyroGuard gyroGuard() {
        return gyro;
    }

    public TiltWatch tiltWatch() {
        return tilt;
    }

    public HeadingCheck headingCheck() {
        return heading;
    }

    public StartAssert startAssert() {
        return startAssert;
    }

    public HeadingGate headingGate() {
        return gate;
    }

    public SpinWatchdog spinWatchdog() {
        return spin;
    }

    public HiveModel hives() {
        return hives;
    }

    /** The INIT seed (the last confirm). */
    public PoseSeed initSeed() {
        return initSeed;
    }

    /** The Pinpoint requests of this loop (GyroGuard's zero pulses, PinpointSetup's settings and read-backs). */
    public OdometryOutputs odometryRequests() {
        return odoReq;
    }

    /** The IMU requests of this loop (re-init, fast heading, burst). */
    public ImuOutputs imuRequests() {
        return imuReq;
    }

    /** The heading gate ran this loop (AUTO, before the first path or within its first seconds). */
    public boolean gateChecked() {
        return gateChecked;
    }

    /** A path may start this loop: always outside AUTO; in AUTO from the loop after the START assert, with no hold. */
    public boolean pathStartAllowed() {
        return pathStartAllowed;
    }

    /** The localization view of the tuning (for tests). */
    public TuningView tuningView() {
        return view;
    }

    /**
     * The INIT screen lines (G12; the AUTO-SPIN lessons: the gyro status, moved-after-seed, the Pinpoint firmware and
     * CRC, the IMU health, the tilt, and the start-assert state), one per line. The caller owns {@code sb}.
     */
    public void initLines(OdometryInputs odo, StringBuilder sb) {
        gyro.statusLine(sb);
        sb.append('\n');
        if (gyro.out().movedAfterSeed) {
            gyro.movedLine(sb);
            sb.append('\n');
        }
        setup.statusLine(odo, sb);
        sb.append('\n');
        sb.append("IMU: ");
        if (heading.imuHealthy()) {
            sb.append("OK");
        } else {
            sb.append(sig.imuReason == RejectReason.NONE ? "not seen" : sig.imuReason.name());
        }
        sb.append('\n');
        sb.append("Tilt: ").append(sig.tiltState.name()).append('\n');
        sb.append("Start: ").append(sig.startState.name());
        if (pose.driveHold) {
            sb.append(", HOLD ").append(pose.holdReason.name());
        }
        sb.append('\n');
    }
}
