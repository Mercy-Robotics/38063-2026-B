package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.DtGuard;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.core.PhaseGuard;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.SticksDrive;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.RearWebcamOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.localization.GyroState;
import org.firstinspires.ftc.teamcode.localization.LocSignals;
import org.firstinspires.ftc.teamcode.localization.LocalizationStep;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.PoseViews;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.shot.MechSources;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotStep;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.SuperStep;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.superstructure.TurretZero;
import org.firstinspires.ftc.teamcode.telemetry.Dashboard;
import org.firstinspires.ftc.teamcode.telemetry.Publisher;
import org.firstinspires.ftc.teamcode.teleop.StartChoice;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.FlowerBelief;

/**
 * One robot in any world. {@link #update()} runs the 17 {@link LoopSection} steps in order, each inside {@link
 * PhaseGuard}.
 * <b>Nothing moves in INIT</b>: step 13 then sends only zero drive power, the LED, and requests that move no actuator.
 * <b>Staggered enables at START</b> spread the inrush current: loop 1 sends drive and turret; loop 2 adds the servos
 * with the flywheel, intake, and indexer held at 0; loop 3 adds those powers and the lift. After STOP every IO gets its
 * safe output.
 * While {@code loc.driveHold} is set, the drive output is exactly 0 with BRAKE. The loop allocates nothing, and
 * decisions read time only from the logged {@link LoopContext} and {@code TimingInputs}, so a replay repeats them.
 */
public final class Robot {
    private static final LoopSection[] SECTIONS = LoopSection.values();
    /** Plan and path chunks an inline worker runs per loop while RUNNING. */
    private static final int INLINE_PLAN_CHUNKS = 8;

    private final Parts parts;
    private final Clock clock;
    private final KineticPort kinetic;
    private final RobotHooks hooks;

    private final Inputs inputs = new Inputs();
    private final Outputs outputs = new Outputs();
    /** The front range sensor is read from this close to a wall (m): every FLOWER dock is at one [est]. */
    static final double FRONT_ARM_M = 0.8;
    private final RobotState state = new RobotState();
    private final LoopContext ctx = new LoopContext();
    /** Kinetic's command clock: this loop's one reading, never a second live read. */
    private final Clock loopClock = () -> ctx.nowNs;

    private final DtGuard dtGuard = new DtGuard();
    private final Alerts alerts = new Alerts();
    private final PhaseGuard guard;
    private final LoopTimer timer;
    private final TxCounter tx;
    private final SlowWriteQueue slowWrites;
    private final TuningShadow tuning;
    private final Publisher publisher;
    /** Practice only: made at the first publish with competition mode off. */
    private Dashboard dashboard;
    private final LocalizationStep loc;
    private final SticksDrive sticks = new SticksDrive();
    private final ComputeWorker worker;
    private final ShotStep shot;
    private final SuperStep sup;
    /** {@link #sup} when it is the production one, else null. */
    private final Superstructure superstructure;
    private final TeleOpProgram teleop;
    private final double[] seedPose = new double[3];
    /** The flywheel power applied last loop (the wheel observer's model input). */
    private double appliedWheelPower;

    private final int driveNanAlert;
    private final int workerStopAlert;
    private final int holdAlert;
    private final int odomUnreliableAlert;
    private final int gyroRefusedAlert;
    private final int headingSuspectAlert;
    private final int pinpointLostAlert;
    private final int headingImuAlert;
    private final int pinpointConfigAlert;
    /** The match-log line of each localization event bit; null for the frequent ones. */
    private final String[] eventLines = new String[LocSignals.EVENT_COUNT];
    private final int longGapAlert;
    private final int rearWebcamAlert;
    private double rearFailedS = Double.NaN;
    private final int loopOverrunAlert;

    private boolean recorderOn = true;
    private boolean publishOn = true;
    private boolean kineticOn = true;
    private boolean timerOn = true;
    private boolean safeAllThisLoop;
    private boolean safeMechanismsThisLoop;
    private long startLoop = -1;

    /** The last {@link #seedPose} request; sequence 0 = none yet. */
    private int seedRequestSeq;
    private double seedRequestXM;
    private double seedRequestYM;
    private double seedRequestHeadingRad;
    private long seededLoop = -1;
    private TurretZero.Carry turretCarry;
    /** An older FLOWER carry is refused (s), as the turret's is. */
    private static final double FLOWER_CARRY_MAX_AGE_S = 30.0;
    private FlowerBelief.Carry flowerCarry;
    private boolean flowerCarryRead;
    private int flowersPulled;
    private int flowersLeft;
    private int cellThirds = -1;
    private int hiveSide = -1;
    private int heldCount = -1;
    private int looseCount = -1;
    /** A swing seen again this soon is the same one (s). */
    private static final double SAME_TIP_S = 3.0;
    /** Our up side before the swing names the CELL that spills. */
    private boolean upAudBeforeTip = true;
    private boolean lastMidTip;
    private double tipSeenS = Double.NEGATIVE_INFINITY;

    // In LoopSection order.
    private final Runnable[] steps = {this::stepClock, this::stepBulkClear, this::stepRead, this::stepRecordInputs,
            this::stepFusion, this::stepGameModel, this::stepIntent, this::stepShot, this::stepSuperstructure,
            this::stepDrive, this::stepMechanisms, this::stepWorker, this::stepWrite, this::stepRecordOutputs,
            this::stepPublish, this::stepKinetic, this::stepLoopTimer};

    public Robot(Parts parts, Clock clock, KineticPort kinetic, RobotHooks hooks) {
        this(parts, clock, MonotonicClock.INSTANCE, kinetic, hooks);
    }

    /** A robot with its own {@link LoopTimer} source (tests and the sim). */
    public Robot(Parts parts, Clock clock, NanoSource loopTimerSource, KineticPort kinetic, RobotHooks hooks) {
        this.parts = parts;
        this.clock = clock;
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        this.hooks = hooks != null ? hooks : new RobotHooks();
        this.guard = new PhaseGuard(alerts);
        this.timer = new LoopTimer(loopTimerSource);
        this.tx = parts.tx();
        this.slowWrites = parts.slowWrites();
        this.tuning = this.hooks.tuning != null ? this.hooks.tuning : new TuningShadow();
        this.sup = this.hooks.superstructure;
        this.superstructure = sup instanceof Superstructure ? (Superstructure) sup : null;
        this.teleop = this.hooks.teleop;
        this.publisher = new Publisher(this.kinetic);
        driveNanAlert = alerts.register("DRIVE_NAN", Alerts.Level.ERROR);
        rearWebcamAlert = alerts.register("BACK_WEBCAM_OFF", Alerts.Level.WARNING);
        longGapAlert = alerts.register("LONG_GAP", Alerts.Level.WARNING);
        loopOverrunAlert = alerts.register("LOOP_OVERRUN", Alerts.Level.WARNING);
        holdAlert = alerts.register("LOC_AUTO_HOLD", Alerts.Level.ERROR);
        odomUnreliableAlert = alerts.register("LOC_ODOM_UNRELIABLE", Alerts.Level.ERROR);
        gyroRefusedAlert = alerts.register("LOC_GYRO_REFUSED", Alerts.Level.WARNING);
        headingSuspectAlert = alerts.register("LOC_HEADING_SUSPECT", Alerts.Level.WARNING);
        pinpointLostAlert = alerts.register("LOC_PINPOINT_LOST", Alerts.Level.ERROR);
        headingImuAlert = alerts.register("LOC_HEADING_SOURCE_IMU", Alerts.Level.WARNING);
        pinpointConfigAlert = alerts.register("LOC_PINPOINT_CONFIG_FAILED", Alerts.Level.WARNING);
        for (int b = 0; b < LocSignals.EVENT_COUNT; b++) {
            long bit = 1L << b;
            boolean frequent = bit == LocSignals.EVT_ODOM_REFUSED || bit == LocSignals.EVT_IMU_REFUSED
                    || bit == LocSignals.EVT_GYRO_ZERO_START || bit == LocSignals.EVT_PINPOINT_FW;
            eventLines[b] = frequent ? null : "LOC " + LocSignals.eventName(b);
        }
        outputs.safeDefaults();
        outputs.drive.resetOpMode();
        state.tuning = tuning;
        loc = new LocalizationStep(tuning, state.loc);
        // Never a surface row on the robot's loop thread: an inline worker is only for the sim and replay. Replay never
        // runs it, but the policy must post as the recorded run did.
        worker = this.hooks.worker != null ? this.hooks.worker
                : this.hooks.inlineRebuild || parts.replaysExtras() ? ComputeWorker.inline(MonotonicClock.INSTANCE)
                : null;
        if (worker != null && !worker.isThreaded()) {
            // Time limits count the loop clock, so a sim seed gives the same run however fast the host is.
            worker.bindNanos(clock::nowNs);
        }
        workerStopAlert = alerts.register("SHOT_WORKER_STOP_SLOW", Alerts.Level.WARNING);
        shot = new ShotStep(new ShotParams(), tuning, alerts, worker, MatchLock.MATCH_LOCK, this.hooks.shotCarry,
                this.hooks.shotSurfaces);
        shot.setReplay(parts.replaysExtras());
        loc.hives().setShotParams(shot.params());
        this.hooks.world.attachHives(loc.hives());

        this.kinetic.setupOnce();
        this.kinetic.forOpMode(loopClock);
    }

    /** One loop. Never throws. */
    public void update() {
        guard.beginLoop();
        if (timerOn) {
            timer.beginLoop();
        }
        for (LoopSection s : SECTIONS) {
            run(s);
        }
    }

    /**
     * Ends the OpMode. A worker still in a chunk after the wait raises an alert; its next start waits for the old
     * thread, so two never share a job.
     */
    public void stop() {
        kinetic.afterOpMode();
        if (worker != null && worker.isThreaded()) {
            try {
                if (!worker.stop(100L)) {
                    alerts.raise(workerStopAlert, "The shot rebuild worker was still in a chunk at stop");
                }
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
        parts.close(); // the webcam portal and its native memory
    }

    /**
     * Requests a field-pose seed (m, m, rad); the device is never written. The request is a logged input that step 5
     * applies at the next READY odometry reading; a replay ignores this call.
     */
    public void seedPose(double xM, double yM, double headingRad) {
        seedRequestSeq++;
        seedRequestXM = xM;
        seedRequestYM = yM;
        seedRequestHeadingRad = headingRad;
    }

    /**
     * AUTO keeps its turret zero in {@code c} every loop, and TeleOp's INIT reads it as a logged input, so TeleOp need not
     * re-home. Call it after construction; a replay ignores it.
     */
    public void turretCarry(TurretZero.Carry c) {
        turretCarry = c;
    }

    /** The same for what AUTO did at the FLOWERs. */
    public void flowerCarry(FlowerBelief.Carry c) {
        flowerCarry = c;
    }

    public Inputs inputs() {
        return inputs;
    }

    public Outputs outputs() {
        return outputs;
    }

    /** From the robot's center to the field edge straight ahead (m); NaN without a pose. */
    static double wallAheadM(RobotState s) {
        double c = StrictMath.cos(s.headingRad);
        double n = StrictMath.sin(s.headingRad);
        double size = FieldFrames.SIZE_M;
        return Math.min(Math.abs(((c > 0.0 ? size : 0.0) - s.xM) / c), Math.abs(((n > 0.0 ? size : 0.0) - s.yM) / n));
    }

    public RobotState state() {
        return state;
    }

    public LoopContext loopContext() {
        return ctx;
    }

    public Alerts alerts() {
        return alerts;
    }

    public PhaseGuard phaseGuard() {
        return guard;
    }

    public LoopTimer loopTimer() {
        return timer;
    }

    public TuningShadow tuningShadow() {
        return tuning;
    }

    public ShotStep shotStep() {
        return shot;
    }

    /** {@link SuperStep#NONE} when none is wired. */
    public SuperStep superStep() {
        return sup;
    }

    /** Null in AUTO. */
    public TeleOpProgram teleop() {
        return teleop;
    }

    public RobotHooks hooks() {
        return hooks;
    }

    /** Null: no practice rebuild. */
    public ComputeWorker worker() {
        return worker;
    }

    /** The step running now, null between steps. */
    public LoopSection currentSection() {
        return guard.current();
    }

    private void run(LoopSection s) {
        boolean timed = timerOn;
        if (timed) {
            timer.begin(s);
        }
        boolean ok = guard.run(s, steps[s.ordinal()]);
        if (timed && timerOn) {
            timer.end(s);
        }
        if (!ok) {
            applySafe(s);
        }
    }

    private void applySafe(LoopSection s) {
        switch (PhaseGuard.safeFor(s)) {
            case ZERO_DT:
                ctx.dtCappedS = 0.0;
                ctx.reseed = true;
                break;
            case SAFE_ALL:
                safeAllThisLoop = true;
                break;
            case LOGGING_OFF:
                recorderOn = false;
                break;
            case POSE_HOLD:
                state.poseTrusted = false;
                state.poseUsedThisLoop = false;
                break;
            case SAFE_MECHANISMS:
                safeMechanismsThisLoop = true;
                break;
            case STICKS_ONLY:
                outputs.drive.safe();
                state.sticksOnly = true;
                break;
            case PUBLISH_OFF:
                publishOn = false;
                break;
            case KINETIC_OFF:
                kineticOn = false;
                break;
            case TIMER_OFF:
                timerOn = false;
                break;
            default:
                break; // SKIP_WRITES: the next loop writes again
        }
    }

    private void stepClock() {
        safeAllThisLoop = false;
        safeMechanismsThisLoop = false;
        tx.beginLoop();
        dtGuard.update(ctx, clock.nowNs());
        alerts.setLoop(ctx.loopIndex);
        alerts.set(longGapAlert, ctx.longGap);
    }

    private void stepBulkClear() {
        parts.hub().beginLoop(ctx.loopIndex, ctx.tS);
    }

    private void stepRead() {
        parts.hub().updateInputs(inputs.hub);
        parts.drive().updateInputs(inputs.drive);
        parts.odometry().updateInputs(inputs.odometry);
        parts.imu().updateInputs(inputs.imu);
        parts.turret().updateInputs(inputs.turret);
        parts.shooter().updateInputs(inputs.shooter);
        parts.lift().updateInputs(inputs.lift);
        parts.indexer().updateInputs(inputs.indexer);
        parts.intake().updateInputs(inputs.intake);
        parts.shovel().updateInputs(inputs.shovel);
        parts.walls().updateInputs(inputs.walls);
        parts.limelight().updateInputs(inputs.limelight);
        parts.webcam().updateInputs(inputs.webcam);
        parts.rearWebcam().updateInputs(inputs.rearWebcam);
        parts.led().updateInputs(inputs.led);
        parts.gamepads().updateInputs(inputs.gamepad);
        parts.match().updateInputs(inputs.match);
        if (!parts.replaysExtras()) {
            inputs.match.seedSeq = seedRequestSeq;
            inputs.match.seedXM = seedRequestXM;
            inputs.match.seedYM = seedRequestYM;
            inputs.match.seedHeadingRad = seedRequestHeadingRad;
            readTurretCarry(inputs.match);
            readFlowerCarry(inputs.match);
        }
        if (parts.replaysExtras()) {
            parts.readExtras(inputs.timing, inputs.tuning, inputs.worker);
            tuning.apply(inputs.tuning);
        } else {
            inputs.timing.readToWriteS = timerOn ? timer.readToWriteMedianS() : 0.0;
            inputs.timing.loopPeriodS = timerOn ? timer.periodMedianS() : 0.0;
            tuning.diff(inputs.tuning);
            inputs.worker.seq = 0;
            inputs.worker.jobKind = 0;
            inputs.worker.payloadCount = 0;
            shot.collect(inputs.worker);
        }
    }

    private void stepRecordInputs() {
        if (recorderOn) {
            hooks.recorder.recordInputs(ctx, inputs);
        }
    }

    private void stepFusion() {
        DriveStep d = hooks.drive;
        boolean pedro = !guard.sticksOnly();
        loc.update(inputs, outputs.drive, pedro && d.following(), pedro ? d.headingErrorRad() : 0.0,
                pedro ? d.pathTurnRadPerS() : 0.0, ctx);
        PoseState p = state.loc;
        QbLocalizer q = loc.localizer();
        LocSignals sig = loc.signals();
        state.xM = p.xM;
        state.yM = p.yM;
        state.headingRad = p.headingRad;
        state.vxMPerS = p.vxMps;
        state.vyMPerS = p.vyMps;
        state.omegaRadPerS = p.omegaRadps;
        state.poseValid = q.seeded();
        state.poseUsedThisLoop = sig.odomAccepted;
        state.poseSeededThisLoop = q.seededThisLoop();
        if (state.poseSeededThisLoop) {
            seededLoop = ctx.loopIndex;
        }
        state.poseSeededLoop = seededLoop;
        // Trusted only on a loop whose reading was used: the path follower must never act on a held pose.
        state.poseTrusted = state.poseValid && state.poseUsedThisLoop;
        PoseViews v = q.views();
        state.pedroXM = v.pedroXM();
        state.pedroYM = v.pedroYM();
        state.pedroHeadingRad = v.pedroHeadingRad();
        state.driverHeadingRad = state.poseValid ? v.driverHeadingRad() : Double.NaN;
        state.pathStartAllowed = loc.pathStartAllowed();
        localizationEvents(sig, p, q);
    }

    /** Conditions go to {@link Alerts}, one-shot events to the match log. */
    private void localizationEvents(LocSignals sig, PoseState p, QbLocalizer q) {
        alerts.set(holdAlert, p.driveHold && (sig.hold || p.pathBlocked));
        alerts.set(odomUnreliableAlert, sig.odomUnreliable);
        alerts.set(gyroRefusedAlert, sig.gyroState == GyroState.REFUSED);
        alerts.set(headingSuspectAlert, p.headingSuspect);
        alerts.set(pinpointLostAlert, q.pinpointLost());
        alerts.set(headingImuAlert, p.headingSource == PoseState.HeadingSource.IMU);
        alerts.set(pinpointConfigAlert, loc.pinpointSetup().configFailed());
        long events = sig.events;
        if (events != 0L && recorderOn) {
            for (int b = 0; b < LocSignals.EVENT_COUNT; b++) {
                if ((events & (1L << b)) != 0L && eventLines[b] != null) {
                    hooks.recorder.qbAuto(eventLines[b]);
                }
            }
        }
    }

    /** The INIT screen's localization and shot lines. */
    public void initLines(StringBuilder sb) {
        loc.initLines(inputs.odometry, sb);
        shot.initLine(sb);
        int s = tuning.slotOf("Pit.DISABLE_FLOWER_CHECK", 0);
        sb.append("\nFLOWER camera check: ").append(tuning.getBoolean(s) ? "OFF" : "ON")
                .append(" (hold LT 1 s; off if a pipe is yellow)");
    }

    public LocalizationStep localization() {
        return loc;
    }

    private void stepGameModel() {
        MatchInputs.Phase phase = inputs.match.phase;
        state.matchPhase = phase;
        if (phase == MatchInputs.Phase.RUNNING) {
            if (startLoop < 0) {
                startLoop = ctx.loopIndex;
            }
            state.loopsSinceStart = ctx.loopIndex - startLoop + 1;
        } else if (phase == MatchInputs.Phase.INIT) {
            startLoop = -1;
            state.loopsSinceStart = 0;
        }
        state.sticksOnly = guard.sticksOnly();
        hooks.world.update(inputs, state, ctx);
        if (flowerCarry != null && inputs.match.opModeKind == MatchInputs.Kind.AUTO) {
            flowerCarry.cellThirds = shot.cells().carry();
            HiveModel h = loc.hives();
            int ours = inputs.match.alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
            flowerCarry.hiveSide = h.confidence(ours) > HiveModel.UNKNOWN ? (h.audUp(ours) ? 1 : 0) : -1;
            if (!inputs.limelight.connected && shot.cells().full() && flowerCarry.hiveSide >= 0) {
                flowerCarry.hiveSide ^= 1; // the last volley's TIP comes before TELEOP
                flowerCarry.cellThirds = 0;
            }
            hooks.world.writeCarry(flowerCarry, ctx.nowNs);
        }
    }

    private void stepIntent() {
        Requests req = state.requests;
        req.clear();
        hooks.requests.update(inputs, state, ctx, req);
        if (req.initConfirm && inputs.match.phase == MatchInputs.Phase.INIT) {
            // The confirm seeds the START PLACE pose (which arms the gyro zero too), or arms the still-only gyro zero
            // alone.
            if (teleop != null && teleop.intent().startChoice().seeds()) {
                StartChoice.startPlace(teleop.intent().alliance(), seedPose);
                seedPose(seedPose[0], seedPose[1], seedPose[2]);
            } else {
                loc.initConfirm();
            }
        }
    }

    /** Copies the superstructure's last-loop state and this loop's requests into the shot step's sources. */
    private void shotSources() {
        MechSources m = shot.sources();
        if (sup == SuperStep.NONE) {
            m.wired = false;
            return;
        }
        SuperState s = state.sup;
        Requests r = state.requests;
        m.wired = true;
        m.ballStaged = s.ballStaged;
        m.piece = s.queue.head();
        if (r.ownNectar && m.piece == BallType.UNKNOWN) {
            m.piece = BallType.OWN_NECTAR;
        }
        m.gateKnown = s.gateKnown;
        m.gatePhaseRad = s.gatePhaseRad;
        m.gateRateRadPerS = s.gateRateRadPerS;
        m.gateFault = s.gateFault;
        m.liftKnown = s.liftKnown;
        m.liftM = s.liftM;
        m.liftSpeedMps = s.liftSpeedMps;
        m.liftMoving = s.lift == SuperState.Lift.MOVING || s.lift == SuperState.Lift.REZERO;
        m.ahead = r.ahead;
        m.aheadXM = r.aheadXM;
        m.aheadYM = r.aheadYM;
        m.aheadHeadingRad = r.aheadHeadingRad;
        m.turretZeroValid = s.turretZeroValid;
        m.turretZeroRad = s.turretZeroRad;
        m.hoodFeedbackValid = s.hoodFeedbackValid;
        m.hoodRad = s.hoodRad;
        m.hoodRateRadPerS = s.hoodRateRadPerS;
        m.holdFire = r.holdFire;
        m.fireMode = r.fireMode;
        m.feedWindowOpen = s.feedWindowOpen;
        m.ballFired = s.ballFired;
        m.firedPiece = s.firedPiece;
        m.firedTimeS = s.firedTimeS;
    }

    private void stepShot() {
        shotSources();
        QbLocalizer q = loc.localizer();
        // dtS is the last loop's period. lastLoopS is a time stamp: using it blocked every shot.
        boolean overrun = ctx.dtS * 1e9 > LoopTimer.HARD_OVERRUN_NS;
        double volts = appliedWheelPower * inputs.hub.batteryV;
        shot.update(inputs, state.loc, state.poseValid, state.poseTrusted, q.pinpointLost(), loc.hives(), ctx, overrun,
                volts, state.shot, state.fire);
        shot.ahead(state.shotAhead);
        // Set every loop, so a localizer reset never leaves a stale goal.
        q.setGoalCell(shot.goalHive(), shot.goalCell());
    }

    /**
     * Runs an inline worker (sim only): one rebuild chunk while no match OpMode is RUNNING, plan and path chunks only
     * while one is.
     */
    private void stepWorker() {
        if (worker == null || worker.isThreaded() || parts.replaysExtras()) {
            return;
        }
        if (inputs.match.phase != MatchInputs.Phase.RUNNING) {
            worker.runInline(1);
            return;
        }
        for (int i = 0; i < INLINE_PLAN_CHUNKS; i++) {
            if (!worker.pending(ComputeWorker.Priority.PLAN) && !worker.pending(ComputeWorker.Priority.PATH)) {
                break;
            }
            worker.runInline(1);
        }
    }

    private void readTurretCarry(MatchInputs m) {
        if (turretCarry == null || m.opModeKind != MatchInputs.Kind.TELEOP) {
            return;
        }
        if (m.phase != MatchInputs.Phase.INIT) {
            turretCarry.clear(); // used up: a later OpMode homes
            return;
        }
        m.turretCarryValid = turretCarry.valid;
        m.turretCarryOffsetCounts = turretCarry.offsetCounts;
        m.turretCarryRaw = turretCarry.lastRaw;
        m.turretCarryNs = turretCarry.writtenNs;
    }

    private void readFlowerCarry(MatchInputs m) {
        if (flowerCarry == null || m.opModeKind != MatchInputs.Kind.TELEOP) {
            return;
        }
        if (m.phase != MatchInputs.Phase.INIT) {
            flowerCarry.clear(); // used up
        } else if (!flowerCarryRead) {
            flowerCarryRead = true; // its age is judged once: a long INIT does not lose it
            double ageS = (ctx.nowNs - flowerCarry.writtenNs) * 1e-9;
            if (flowerCarry.valid && ageS >= 0.0 && ageS <= FLOWER_CARRY_MAX_AGE_S) {
                flowersPulled = flowerCarry.pulled;
                flowersLeft = flowerCarry.left;
                cellThirds = flowerCarry.cellThirds;
                hiveSide = flowerCarry.hiveSide;
                heldCount = flowerCarry.heldCount;
                looseCount = flowerCarry.looseCount;
                System.arraycopy(flowerCarry.looseBalls, 0, m.looseBalls, 0, looseCount);
            }
        }
        m.flowersPulled = flowersPulled;
        m.flowersLeft = flowersLeft;
        m.cellThirds = cellThirds;
        m.hiveSide = hiveSide;
        m.heldCount = heldCount;
        m.looseCount = looseCount;
    }

    /** G409: our HIVE's balls fall for a moment after its swing starts, and we may stand under them. */
    private void fillSpill(Superstructure.DockFacts f) {
        boolean red = inputs.match.alliance != Alliance.BLUE;
        int hive = red ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        boolean midTip = loc.hives().midTip(hive, ctx.nowNs);
        if (!midTip) {
            upAudBeforeTip = loc.hives().audUp(hive);
        } else if (!lastMidTip && ctx.tS - tipSeenS > SAME_TIP_S) {
            tipSeenS = ctx.tS;
        }
        lastMidTip = midTip;
        f.hiveFalling = ctx.tS - tipSeenS <= SpillFallZone.FALL_S;
        double x = red ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        double y = FieldConfig.FIELD_SIZE_M / 2.0 + (upAudBeforeTip ? -1.0 : 1.0) * FieldConfig.HIVE_AIM_OUT_M;
        f.nearHive = !state.poseValid || SpillFallZone.footprintDistance(x, y, state.xM, state.yM, state.headingRad)
                < SpillFallZone.RADIUS_M;
    }

    private void stepSuperstructure() {
        outputs.safeDefaults();
        // Sent in INIT too: they move nothing.
        outputs.odometry.copyFrom(loc.odometryRequests());
        outputs.imu.copyFrom(loc.imuRequests());
        if (superstructure != null && teleop != null) {
            teleop.fillDock(state, ctx.tS, superstructure.dock);
        }
        if (superstructure != null) {
            fillSpill(superstructure.dock);
        }
        sup.update(inputs, state, state.requests, ctx, outputs);
        if (turretCarry != null && superstructure != null && inputs.match.opModeKind == MatchInputs.Kind.AUTO) {
            superstructure.zero.writeCarry(turretCarry, ctx.nowNs);
        }
        if (flowerCarry != null && inputs.match.opModeKind == MatchInputs.Kind.AUTO) {
            flowerCarry.heldCount = state.sup.countKnown ? state.sup.limitCount() : -1;
        }
        if (teleop != null) {
            teleop.outputs(inputs, state, ctx, outputs.gamepad, outputs.led);
        }
        if (sup != SuperStep.NONE) {
            SuperState s = state.sup;
            loc.setMechanismZeros(s.turretZeroValid, s.turretZeroRad, s.liftZeroValid, s.liftZeroCounts);
        }
    }

    private void stepMechanisms() {
        sup.mechanisms(inputs, state, ctx, outputs);
    }

    private void stepDrive() {
        if (guard.sticksOnly()) {
            sticks.step(inputs, state, ctx, outputs.drive);
        } else {
            hooks.drive.step(inputs, state, ctx, outputs.drive);
        }
        if (state.loc.driveHold) {
            outputs.drive.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.POSE_HOLD);
            outputs.drive.brake = true;
        }
    }

    private void stepWrite() {
        slowWrites.beginLoop();
        if (safeAllThisLoop) {
            outputs.drive.safe();
            outputs.safeMechanisms();
        } else if (safeMechanismsThisLoop) {
            outputs.safeMechanisms();
        }
        DriveOutputs drive = outputs.drive;
        if (drive.takeNanEvent()) {
            alerts.raise(driveNanAlert, drive.nanSource().name());
        }
        MatchInputs.Phase phase = inputs.match.phase;
        appliedWheelPower = 0.0;
        if (phase == MatchInputs.Phase.RUNNING) {
            long k = state.loopsSinceStart;
            parts.drive().applyOutputs(drive);
            parts.turret().applyOutputs(outputs.turret);
            if (k >= 2) {
                if (k < 3) {
                    outputs.shooter.wheelPower = 0.0;
                    outputs.intake.rollerPower = 0.0;
                    outputs.indexer.rollerPower = 0.0;
                }
                parts.shooter().applyOutputs(outputs.shooter);
                appliedWheelPower = outputs.shooter.wheelPower;
                parts.indexer().applyOutputs(outputs.indexer);
                parts.intake().applyOutputs(outputs.intake);
                parts.shovel().applyOutputs(outputs.shovel);
            }
            if (k >= 3) {
                parts.lift().applyOutputs(outputs.lift);
            }
        } else {
            drive.safe();
            parts.drive().applyOutputs(drive);
            if (phase == MatchInputs.Phase.STOPPED) {
                outputs.safePowers(); // the shovel's stop output holds a moving bail where it is
                parts.turret().applyOutputs(outputs.turret);
                parts.shooter().applyOutputs(outputs.shooter);
                parts.indexer().applyOutputs(outputs.indexer);
                parts.intake().applyOutputs(outputs.intake);
                parts.shovel().applyOutputs(outputs.shovel);
                parts.lift().applyOutputs(outputs.lift);
            }
        }
        parts.hub().endOutputs(phase == MatchInputs.Phase.STOPPED);
        parts.odometry().applyOutputs(outputs.odometry);
        parts.imu().applyOutputs(outputs.imu);
        outputs.walls.docking = state.sup.shovel != SuperState.Shovel.STOW;
        outputs.walls.frontArmed = outputs.walls.docking || wallAheadM(state) < FRONT_ARM_M;
        parts.walls().applyOutputs(outputs.walls);
        parts.limelight().applyOutputs(outputs.limelight);
        hooks.world.webcamRequest(inputs, state, outputs.webcam);
        parts.webcam().applyOutputs(outputs.webcam);
        boolean rearFailed = inputs.rearWebcam.failed;
        rearFailedS = !rearFailed ? Double.NaN : Double.isNaN(rearFailedS) ? ctx.tS : rearFailedS;
        // while running only for a moment: an alert hides the driver's endgame line
        alerts.set(rearWebcamAlert, rearFailed && (inputs.match.phase == MatchInputs.Phase.INIT || ctx.tS - rearFailedS < 5.0));
        outputs.rearWebcam.enabled = inputs.rearWebcam.present && inputs.match.phase != MatchInputs.Phase.STOPPED;
        outputs.rearWebcam.ballFpsCap = RearWebcamOutputs.BALL_FPS;
        parts.rearWebcam().applyOutputs(outputs.rearWebcam);
        parts.led().applyOutputs(outputs.led);
        parts.gamepads().applyOutputs(outputs.gamepad);
        slowWrites.runOne();
    }

    private void stepRecordOutputs() {
        if (recorderOn) {
            hooks.recorder.recordDiagnostics(timerOn ? timer : null, slowWrites);
            hooks.recorder.recordShot(state.shot, state.fire);
            hooks.recorder.recordOutputs(ctx, outputs);
        }
    }

    private void stepPublish() {
        if (publishOn) {
            publisher.publish(inputs, ctx, timer, tx);
            publisher.publishShot(state.shot, state.fire);
            if (kinetic.live() && !kinetic.isCompetitionMode()) {
                if (dashboard == null) {
                    dashboard = new Dashboard(this);
                }
                dashboard.publish();
            }
        }
    }

    private void stepKinetic() {
        if (kineticOn) {
            kinetic.estimator(loc.localizer().estimator()); // sends in practice only
            kinetic.loop();
        }
    }

    private void stepLoopTimer() {
        if (timerOn) {
            timer.endLoop(ctx.loopIndex, tx);
            alerts.set(loopOverrunAlert, timer.lastWasHardOverrun());
        }
    }
}
