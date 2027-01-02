package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * Step 5 as {@code Robot} runs it: the auto-spin guards, then {@link QbLocalizer}, then the path block and the AUTO gates.
 * It reads only logged inputs, last loop's drive command, and the loop time, so a replay repeats it bit for bit. The
 * Pinpoint and IMU requests go into its own {@link #odometryRequests()} and {@link #imuRequests()}, which {@code Robot}
 * copies after its safe defaults.
 */
public final class LocalizationStep {
    /** The sigmas of a start seed: normal to the start wall, along it, and heading. */
    private final double[] startSigmas = new double[3];
    /** How long before START an accepted FULL tag fix still counts for the heading gate (s). */
    private static final double GATE_TAG_INIT_WINDOW_S = 2.0;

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

    private int seedSeqApplied;
    private boolean started;
    private boolean zerosOwned;
    private boolean ownTurretZeroValid;
    private double ownTurretZeroRad;
    private boolean ownLiftZeroValid;
    private long ownLiftZeroCounts;
    /** A TeleOp INIT confirm without a seed waits for the next loop. */
    private boolean confirmPending;
    /** The tilt level reference is taken on the next still window. */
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
    private boolean pathStartAllowed = true;

    /** Fills {@code pose} each loop, with the limits of {@code view} (null: the defaults). */
    public LocalizationStep(TuningView view, PoseState pose) {
        this.pose = pose;
        odom = new OdometryGuard();
        setup = new PinpointSetup();
        gyro = new GyroGuard();
        tilt = new TiltWatch();
        heading = new HeadingCheck();
        startAssert = new StartAssert();
        gate = new HeadingGate();
        spin = new SpinWatchdog();
        loc = new QbLocalizer(view);
        ContactAnchors.startSigmas(startSigmas);
        frame.signals = sig;
        frame.hives = hives;
        reset();
    }

    /** A new OpMode. */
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
        pathStartAllowed = true;
    }

    /**
     * One loop.
     *
     * @param lastDrive       last loop's drive command
     * @param following       the drive step was following a path on the last loop
     * @param headingErrRad   the drive's heading error on the last loop (0 when idle)
     * @param pathTurnRadPerS the turn rate the path asked for on the last loop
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

        if (m.seedSeq != seedSeqApplied) {
            seedSeqApplied = m.seedSeq;
            if (m.seedSeq != 0) {
                initSeed.set(PoseSeed.Kind.INIT_CONFIRM, m.seedXM, m.seedYM, m.seedHeadingRad, startSigmas[0],
                        startSigmas[1], startSigmas[2], nearestWallNormalRad(m.seedXM, m.seedYM), ctx.nowNs);
                loc.seed(initSeed);
                gyro.initConfirm();
                tiltRefPending = true;
                heading.setSeed();
            }
        }
        if (auto && !running) {
            // field setup puts red's audience CELL and blue's rear CELL up (EFG 11.1); tags confirm or correct it
            hives.assume(TagMap.HIVE_RED, true);
            hives.assume(TagMap.HIVE_BLUE, false);
        }
        // the TeleOp INIT confirm with no start pose: arms the gyro zero, seeds nothing
        if (confirmPending) {
            confirmPending = false;
            if (!running) {
                gyro.initConfirm();
                tiltRefPending = true;
            }
        }
        // nothing is zeroed after START; AUTO re-asserts the start pose
        boolean startLoop = running && !started;
        if (startLoop) {
            started = true;
            startNs = ctx.nowNs;
            gyro.start();
            if (auto) {
                startAssert.start(initSeed, ctx);
            }
        }

        odom.accept(o, ctx, sig);
        setup.process(o, gyro, ctx, odoReq, sig);
        boolean driveZero = lastDrive == null || lastDrive.isZero();
        gyro.process(o, imu, heading.imuHealthy(), driveZero, ctx, odoReq, sig);
        // The tilt level reference waits for the same still window as the gyro zero. A confirm that never saw one before
        // START takes it at START, when the robot stands on its start tile.
        if (tiltRefPending && imu.connected && (gyro.stillNow() || startLoop)) {
            tilt.setLevelReference(imu.pitchRad, imu.rollRad);
            tiltRefPending = false;
        }
        boolean bump = tilt.bump(o, sig.odomAccepted);
        tilt.process(imu, bump, 0, ctx, sig);
        // After START a Pinpoint reset moves its heading without a turn, so the heading check re-bases on it. Before
        // START the step is kept: the heading gate's IMU rule must see an INIT reset after the robot was turned.
        boolean resetExpected = odom.out().resetExpected;
        // TELEOP has no such gate: its check starts at START, or the INIT reset itself would read as a disagreement.
        boolean rebase = started && (sig.resetSeen || resetExpected || lastResetExpected) || startLoop && !auto;
        lastResetExpected = resetExpected;
        heading.process(sig.odomHeadingRad, sig.odomAccepted, rebase, loc.rangeLayer().offsetHeadingRad(), imu,
                running, auto, ctx, sig);
        startAssert.process(o, gyro.zeroInProgress(), initSeed, ctx, sig);
        StartAssert.Out sa = startAssert.out();
        if (sa.assertedEvent) {
            heading.setSeed();
            if (sa.retaken) {
                loc.seed(sa.request); // a reset landed since the seed: rebuild T from the START seed
            }
        }
        // ODOM_UNRELIABLE stops the path with zero power while the refusals go on; the path resumes once the link counts
        // as reliable again. It starts only on a refused reading (the window of a zero that just ended is not a fault),
        // and not while START waits for its clean reading.
        if (auto && running && sig.odomUnreliable && !sig.odomAccepted
                && sig.startState != LocSignals.StartState.WAITING && sig.startState != LocSignals.StartState.IDLE) {
            odomHolding = true;
        } else if (!sig.odomUnreliable || !auto || !running) {
            odomHolding = false;
        }

        frame.odometry = o;
        frame.imu = imu;
        frame.turret = in.turret;
        frame.lift = in.lift;
        frame.walls = in.walls;
        frame.limelight = in.limelight;
        frame.match = m;
        frame.ehLost = in.hub.ehLink != HubInputs.Link.LINK_OK;
        // The superstructure's zeros are last loop's. With none wired, the turret and lift are taken to start on their
        // stops.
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

        // the path block: not latched
        boolean lost = loc.pinpointLost();
        if (lost) {
            resumeNeedsTrust = true;
        } else if (resumeNeedsTrust && pose.trust.pathsAllowed()) {
            resumeNeedsTrust = false;
        }
        TagUpdate.Out t = loc.tagOut();
        boolean fullFix = t.accepted && t.mode == TagSolver.Mode.FULL && !t.demoted;
        if (pose.headingSuspect && (!lastSuspect || sig.resetSeen || sig.raised(LocSignals.EVT_PINPOINT_BACK))) {
            suspectConfirmed = false; // a new doubt needs a new confirmation
        }
        if (sig.raised(LocSignals.EVT_PINPOINT_BACK)) {
            heading.restartHistory();
        }
        if (pose.headingSuspect && !suspectConfirmed) {
            suspectConfirmed = heading.confirmsHeading() || fullFix;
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

        // the AUTO gates
        gate.observe(sig.odomAccepted);
        if (following) {
            firstPathStarted = true;
        }
        if (fullFix) {
            // the solved heading against the heading it was predicted at (before the frame's own update)
            haveTagFix = true;
            tagFixNs = t.captureNs;
            tagFixHeadingRad = t.hRad;
            tagFixPredHeadingRad = t.predHRad;
        }
        boolean gateHold = false;
        RejectReason gateReason = RejectReason.NONE;
        if (auto && running) {
            // Only until the first path starts (and while a failed gate stands latched): between legs the start-heading
            // and turning-at-rest rules do not hold. HeadingCheck and SpinWatchdog cover the later paths.
            if (!firstPathStarted || gate.out().latched) {
                HeadingGate.In g = gate.in();
                HeadingCheck.Out hc = heading.out();
                g.odomAccepted = sig.odomAccepted;
                g.gyro = sig.gyroState;
                g.drivePowerZero = driveZero;
                g.turnRateRadPerS = odom.out().omegaRadPerS;
                g.headingRad = pose.headingRad;
                g.startHeadingRad = initSeed.valid() ? initSeed.headingRad : pose.headingRad;
                g.imuHealthy = heading.imuHealthy() && hc.seedValid;
                g.imuChangeSinceSeedRad = hc.imuSinceSeedRad;
                g.pinpointChangeSinceSeedRad = hc.pinpointSinceSeedRad;
                g.tagFixValid = haveTagFix && (tagFixNs - startNs) * 1e-9 >= -GATE_TAG_INIT_WINDOW_S;
                g.tagHeadingRad = tagFixHeadingRad;
                g.fusedHeadingRad = tagFixPredHeadingRad;
                gate.check(ctx, sig);
                gateHold = gate.out().hold;
                gateReason = gate.out().reason;
            }
            double speed = Math.sqrt(pose.vxMps * pose.vxMps + pose.vyMps * pose.vyMps);
            spin.process(lastDrive, headingErrRad, pathTurnRadPerS, speed, imu, heading.imuHealthy(), true, ctx, sig);
        }

        // the hold and the path-start permit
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

        imuReq.requestReinit = heading.out().wantReinit;
        imuReq.fastHeading = sig.fastHeadingWanted || (auto && running)
                || pose.pathBlockReason == RejectReason.HEADING_SUSPECT;
        imuReq.burstRequested = tilt.burstWanted();
    }

    /** The inward normal of the field wall nearest to (x, y). */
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

    public PoseState pose() {
        return pose;
    }

    public LocSignals signals() {
        return sig;
    }

    /**
     * The pipeline to ask for, -1 for none. The switch can block up to 15 s a try, 3 tries at most, and the SDK's stuck
     * limit is 5 s, so only a camera that answers now and is on another pipeline is asked; the hardware asks only in INIT.
     * shortcut: a camera that hangs within the 250 ms before {@code connected} turns false, or during the switch, can still
     * hold INIT that long; send the switch from its own thread if that is ever seen.
     */
    public int pipelineRequest(LimelightInputs ll) {
        int tags = loc.aprilTagPipeline();
        return ll.connected && ll.hubStampNs != 0L && ll.pipeline != tags ? tags : -1;
    }

    /** INIT warning: no tag is used while the Limelight is silent or on another pipeline. */
    public void cameraLine(LimelightInputs ll, StringBuilder sb) {
        if (!ll.connected || ll.hubStampNs == 0L) {
            sb.append("Limelight gives no answer: check its USB cable, then STOP and INIT again\n");
        } else if (ll.pipeline != loc.aprilTagPipeline()) {
            sb.append("Limelight on pipeline ").append(ll.pipeline).append(", not ").append(loc.aprilTagPipeline())
                    .append(": no tags. STOP and INIT again\n");
        }
    }

    public QbLocalizer localizer() {
        return loc;
    }

    public PinpointSetup pinpointSetup() {
        return setup;
    }

    /** The superstructure's turret and lift zeros, for the next loop. */
    public void setMechanismZeros(boolean turretZeroValid, double turretZeroRad, boolean liftZeroValid,
                                  long liftZeroCounts) {
        zerosOwned = true;
        ownTurretZeroValid = turretZeroValid;
        ownTurretZeroRad = turretZeroRad;
        ownLiftZeroValid = liftZeroValid;
        ownLiftZeroCounts = liftZeroCounts;
    }

    /** {@link LocFrame#turretZeroChecked}, for the next loop. */
    public void setTurretZeroChecked(boolean checked) {
        frame.turretZeroChecked = checked;
    }

    /** {@link LocFrame#turretZeroUntagged}, for the next loop. */
    public void setTurretZeroUntagged(boolean untagged) {
        frame.turretZeroUntagged = untagged;
    }

    /** The TeleOp INIT confirm with no start pose. Ignored after START; one with a start pose goes through a seed. */
    public void initConfirm() {
        confirmPending = true;
    }

    public GyroGuard gyroGuard() {
        return gyro;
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

    public OdometryOutputs odometryRequests() {
        return odoReq;
    }

    public ImuOutputs imuRequests() {
        return imuReq;
    }

    /** A path may start this loop: always outside AUTO; in AUTO from the loop after the START assert, with no hold. */
    public boolean pathStartAllowed() {
        return pathStartAllowed;
    }

    /** The robot is over 3 in or 5 deg from the start pose it was seeded at. */
    public boolean offStartSpot() {
        double dx = pose.xM - initSeed.xM;
        double dy = pose.yM - initSeed.yM;
        return initSeed.valid() && loc.seeded() && (dx * dx + dy * dy > StartAssert.START_POSE_TOL_M
                * StartAssert.START_POSE_TOL_M
                || Angles.distance(pose.headingRad, initSeed.headingRad) > StartAssert.START_POSE_TOL_RAD);
    }

    /** The INIT screen lines. */
    public void initLines(OdometryInputs odo, StringBuilder sb) {
        gyro.statusLine(sb);
        sb.append('\n');
        if (auto && (offStartSpot() || gyro.out().movedAfterSeed)) {
            sb.append("Robot moved off its start spot: put it back, then press X or B\n");
        } else if (gyro.out().movedAfterSeed) {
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
