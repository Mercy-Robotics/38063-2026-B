package org.firstinspires.ftc.teamcode;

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
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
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
import org.firstinspires.ftc.teamcode.telemetry.Dashboard;
import org.firstinspires.ftc.teamcode.telemetry.Publisher;
import org.firstinspires.ftc.teamcode.teleop.StartChoice;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;

/**
 * One robot, any world (ARCHITECTURE.md 5.1, 6.3; the template's name, Queen Bee's contents). {@link #update()} runs the
 * 17 steps of 5.1 in order, each inside {@link PhaseGuard} and timed by {@link LoopTimer}:
 * <ol>
 *   <li>clock read once and {@link DtGuard};</li>
 *   <li>{@code HubIO.beginLoop} (bulk clears, G12);</li>
 *   <li>the read phase in a fixed order, then timing, the tuning diff, and the worker copy into {@link Inputs};</li>
 *   <li>{@code InputRecorder.recordInputs};</li>
 *   <li>{@link LocalizationStep}: the auto-spin guards, {@code QbLocalizer}, and the AUTO gates (M3), filling
 *       {@code RobotState.loc} and its M1 mirror fields;</li>
 *   <li>match phase and the loops since START (the game model grows in M3 to M6);</li>
 *   <li>the {@code RequestSource} ({@code RobotHooks.requests}) into a cleared {@code RobotState.requests}; a TeleOp
 *       INIT confirm seeds the START PLACE pose ({@link #seedPose}) or, with no start pose, arms the still-only gyro
 *       zero ({@code LocalizationStep.initConfirm}; M5-PLAN.md G24);</li>
 *   <li>{@link ShotStep}: the shot solve, its check, and the fire gate, filling {@code RobotState.shot} and
 *       {@code RobotState.fire}; the M4 "unknown" sources, the fire mode, and last loop's fire events come from the
 *       superstructure ({@link MechSources}, M5 G8, G9) when one runs;</li>
 *   <li>safe defaults for every output, the localization requests, the TeleOp dock facts, then the {@code SuperStep}
 *       ({@code RobotHooks.superstructure}: goals to sub-machines and setpoints, filling {@code RobotState.sup}); then
 *       the TeleOp rumble and LED ({@code TeleOpProgram.outputs}) and the mechanism zeros for step 5;</li>
 *   <li>{@code DriveStep} ({@link SticksDrive} after a drive-step exception);</li>
 *   <li>the mechanism controllers ({@code SuperStep.mechanisms}, measured uncapped {@code dt}); a throw leaves every
 *       mechanism at its safe output;</li>
 *   <li>worker: an inline {@link ComputeWorker} runs one practice-rebuild chunk while no match OpMode runs, only when
 *       the hooks ask for it ({@code RobotHooks.inlineRebuild}: the sim); the robot's threaded worker runs on its own,
 *       and with no worker there is no practice rebuild; replay never runs it; the planner's posts come in M7;</li>
 *   <li>the write phase in a fixed order, then at most one slow write;</li>
 *   <li>{@code InputRecorder.recordOutputs};</li>
 *   <li>{@link Publisher};</li>
 *   <li>{@code KineticPort.estimator} (the pinned estimator's {@code send()}, practice only) and
 *       {@code KineticPort.loop()}, once, last;</li>
 *   <li>{@link LoopTimer} end of loop.</li>
 * </ol>
 * <b>Nothing moves in INIT</b> (5.1, G18): while the match phase is INIT, step 13 sends only zero drive power, the LED,
 * and the non-actuator requests (the GyroGuard and PinpointSetup odometry requests, the IMU burst, re-init, and fast
 * heading requests, wall pacing, pipeline choices, rumble); no mechanism IO is
 * written. <b>Staggered enables at START</b> (7.2): the first RUNNING loop sends drive and turret; the second adds the
 * servos (hood, gate, escapement, shovel) with the flywheel, intake, and indexer motors held at 0; the third adds the
 * flywheel, intake, indexer, and lift powers. After STOP every IO is sent its safe output.
 * <p>
 * <b>The AUTO drive hold</b> (LOCALIZATION.md 6.6.5, 6.6.6; M3 G11): while {@code RobotState.loc.driveHold} is set the
 * drive step's output is replaced by exactly 0 on all four wheels (BRAKE). The 6.6.8 localization events go to
 * {@link Alerts} (as conditions) and to the recorder's {@code QB-AUTO} text channel (one short line each).
 * <p>
 * <b>The shot step (M4)</b> reads the logged inputs, the localization output, and the step-3 tuning view only; a
 * surface swap is a logged {@code WorkerInputs} value (collected at step 3, applied at step 8), so replay swaps on the
 * same loop. The solution and the gate record are logged every loop at step 14.
 * <p>
 * Only {@code Robot}, {@code telemetry}, and {@code logging} read {@link LoopTimer} and {@link TxCounter} (G24); a
 * timing value a decision needs reaches it through the logged {@code TimingInputs}. The loop allocates nothing.
 */
public final class Robot {
    private static final LoopSection[] SECTIONS = LoopSection.values();
    /** Plan and path chunks an inline worker runs per loop while RUNNING (AUTONOMY.md 3). */
    private static final int INLINE_PLAN_CHUNKS = 8;

    private final Parts parts;
    private final Clock clock;
    private final KineticPort kinetic;
    private final RobotHooks hooks;

    private final Inputs inputs = new Inputs();
    private final Outputs outputs = new Outputs();
    private final RobotState state = new RobotState();
    private final LoopContext ctx = new LoopContext();
    /** Kinetic's command clock: this loop's one clock reading (step 1), never a second live read (ARCHITECTURE.md 15). */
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
    /** The superstructure behind {@link #sup} when it is the production one (its dock facts and zeros), else null. */
    private final Superstructure superstructure;
    private final TeleOpProgram teleop;
    private final double[] seedPose = new double[3];
    /** The flywheel power the write phase applied last loop (the wheel observer's model input). */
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
    /** The QB-AUTO line of each 6.6.8 event bit (built once; null for the frequent ones that stay out of the text log). */
    private final String[] eventLines = new String[LocSignals.EVENT_COUNT];
    private final int longGapAlert;
    private final int loopOverrunAlert;

    private boolean recorderOn = true;
    private boolean publishOn = true;
    private boolean kineticOn = true;
    private boolean timerOn = true;
    private boolean safeAllThisLoop;
    private boolean safeMechanismsThisLoop;
    private long startLoop = -1;

    /** The last {@link #seedPose} request (copied into {@code MatchInputs} at step 3; 0 = none yet). */
    private int seedRequestSeq;
    private double seedRequestXM;
    private double seedRequestYM;
    private double seedRequestHeadingRad;
    private long seededLoop = -1;

    private final Runnable[] steps = new Runnable[SECTIONS.length];

    /** A robot timed by the monotonic clock's nanoseconds (the robot and most tests). */
    public Robot(Parts parts, Clock clock, KineticPort kinetic, RobotHooks hooks) {
        this(parts, clock, MonotonicClock.INSTANCE, kinetic, hooks);
    }

    /** A robot with its own {@link LoopTimer} source (tests and the sim's timing plan). */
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
        // M4 review: never a surface row on the loop thread of the robot; an inline worker only for the sim (the hooks
        // say so) and for replay (it never runs there; the policy must post as the recorded run did)
        worker = this.hooks.worker != null ? this.hooks.worker
                : this.hooks.inlineRebuild || parts.replaysExtras() ? ComputeWorker.inline(MonotonicClock.INSTANCE)
                : null;
        if (worker != null && !worker.isThreaded()) {
            // an inline worker's time limits (and the planner's clock) count the robot's loop clock, not the host's
            // wall clock: the sim's clock in the sim, so a seed gives the same run however fast the host runs
            worker.bindNanos(clock::nowNs);
        }
        workerStopAlert = alerts.register("SHOT_WORKER_STOP_SLOW", Alerts.Level.WARNING);
        shot = new ShotStep(new ShotParams(), tuning, alerts, worker, MatchLock.MATCH_LOCK, this.hooks.shotCarry,
                this.hooks.shotSurfaces);
        shot.setReplay(parts.replaysExtras());
        loc.hives().setShotParams(shot.params()); // G14: the HIVE model's target reads the tuning view's values
        this.hooks.world.attachHives(loc.hives()); // AUTONOMY.md 3: the world's HIVE belief reads TIPs and the up side

        steps[LoopSection.CLOCK.ordinal()] = this::stepClock;
        steps[LoopSection.BULK_CLEAR.ordinal()] = this::stepBulkClear;
        steps[LoopSection.READ.ordinal()] = this::stepRead;
        steps[LoopSection.RECORD_INPUTS.ordinal()] = this::stepRecordInputs;
        steps[LoopSection.FUSION.ordinal()] = this::stepFusion;
        steps[LoopSection.GAME_MODEL.ordinal()] = this::stepGameModel;
        steps[LoopSection.INTENT.ordinal()] = this::stepIntent;
        steps[LoopSection.SHOT.ordinal()] = this::stepShot;
        steps[LoopSection.SUPERSTRUCTURE.ordinal()] = this::stepSuperstructure;
        steps[LoopSection.DRIVE.ordinal()] = this::stepDrive;
        steps[LoopSection.MECHANISMS.ordinal()] = this::stepMechanisms;
        steps[LoopSection.WORKER_POST.ordinal()] = this::stepWorker;
        steps[LoopSection.WRITE.ordinal()] = this::stepWrite;
        steps[LoopSection.RECORD_OUTPUTS.ordinal()] = this::stepRecordOutputs;
        steps[LoopSection.PUBLISH.ordinal()] = this::stepPublish;
        steps[LoopSection.KINETIC_LOOP.ordinal()] = this::stepKinetic;
        steps[LoopSection.LOOP_TIMER.ordinal()] = this::stepLoopTimer;

        this.kinetic.setupOnce();
        this.kinetic.forOpMode(loopClock);
    }

    /** One loop: the 17 steps in order. Never throws. */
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
     * The OpMode stopped: Kinetic's command clock is released, and a threaded rebuild worker is stopped (it finishes its
     * chunk; the carry keeps the finished rows for the next INIT). A stop that does not end within its wait raises
     * {@code SHOT_WORKER_STOP_SLOW}; the worker's next start waits for the old thread, so two never share a job.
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
     * Requests a field-pose seed (the offset; the device is never written). The request is an input: step 3 copies it into
     * {@code MatchInputs}, step 4 logs it, and step 5 seeds at the next READY odometry reading. A replay takes it from the
     * log and ignores this call.
     */
    public void seedPose(double xM, double yM, double headingRad) {
        seedRequestSeq++;
        seedRequestXM = xM;
        seedRequestYM = yM;
        seedRequestHeadingRad = headingRad;
    }

    // ------------------------------------------------------------------------------------------------ views

    public Inputs inputs() {
        return inputs;
    }

    public Outputs outputs() {
        return outputs;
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

    /** The shot step (solver, gate, surfaces, rebuild rule): tests and telemetry read it. */
    public ShotStep shotStep() {
        return shot;
    }

    /** The step 9 and 11 superstructure ({@link SuperStep#NONE} when none is wired). */
    public SuperStep superStep() {
        return sup;
    }

    /** The TeleOp program, or null. */
    public TeleOpProgram teleop() {
        return teleop;
    }

    /** The hooks this robot runs (the AUTO shell reads its request source from them). */
    public RobotHooks hooks() {
        return hooks;
    }

    /** The rebuild worker: the hooks', an inline one (sim, replay), or null (no practice rebuild). */
    public ComputeWorker worker() {
        return worker;
    }

    /** The step running now (null between steps): tests tag recorded calls with it. */
    public LoopSection currentSection() {
        return guard.current();
    }

    // ------------------------------------------------------------------------------------------------ steps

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
                break; // SKIP_WRITES: the step already stopped; the next loop writes again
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
        parts.led().updateInputs(inputs.led);
        parts.gamepads().updateInputs(inputs.gamepad);
        parts.match().updateInputs(inputs.match);
        if (!parts.replaysExtras()) {
            inputs.match.seedSeq = seedRequestSeq;
            inputs.match.seedXM = seedRequestXM;
            inputs.match.seedYM = seedRequestYM;
            inputs.match.seedHeadingRad = seedRequestHeadingRad;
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
            shot.collect(inputs.worker); // the surface fields: cleared, then the newest rebuild result (a logged input)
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
        // Trusted only on a loop whose reading was used: a held pose (not READY, a bad read, a dropout) is never
        // followed (AUTO-SPIN 6.1 "Pedro must never act on a bad read"; LOCALIZATION.md 6.6.3).
        state.poseTrusted = state.poseValid && state.poseUsedThisLoop;
        PoseViews v = q.views();
        state.pedroXM = v.pedroXM();
        state.pedroYM = v.pedroYM();
        state.pedroHeadingRad = v.pedroHeadingRad();
        state.driverHeadingRad = state.poseValid ? v.driverHeadingRad() : Double.NaN;
        state.pathStartAllowed = loc.pathStartAllowed();
        localizationEvents(sig, p, q);
    }

    /** The 6.6.8 events: conditions to {@link Alerts} (edge-triggered), one-shot events to the QB-AUTO text channel. */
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

    /**
     * The INIT screen's localization lines (G12): the gyro status, a moved-after-seed warning, the Pinpoint firmware and
     * CRC, the IMU health, the tilt, and the start-assert state. The OpModes print them when they run {@code Robot}
     * (M5, M6). Allocation: only what the caller's {@code sb} grows by.
     */
    public void initLines(StringBuilder sb) {
        loc.initLines(inputs.odometry, sb);
        shot.initLine(sb);
    }

    /** The localization step (guards, localizer, gates): tests and telemetry read it. */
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
        // AUTONOMY.md 3: the world model, after the game model, every loop (INIT too)
        hooks.world.update(inputs, state, ctx);
    }

    /** Step 7: this loop's requests (cleared first; the source sets the mode's default every loop). */
    private void stepIntent() {
        Requests req = state.requests;
        req.clear();
        hooks.requests.update(inputs, state, ctx, req);
        if (req.initConfirm && inputs.match.phase == MatchInputs.Phase.INIT) {
            // AUTO-SPIN (G24): the confirm seeds the START PLACE pose (which arms the gyro zero too), or arms the
            // still-only gyro zero alone; both act at the next step 3 and 5, from this loop's logged inputs
            if (teleop != null && teleop.intent().startChoice().seeds()) {
                StartChoice.startPlace(teleop.intent().alliance(), seedPose);
                seedPose(seedPose[0], seedPose[1], seedPose[2]);
            } else {
                loc.initConfirm();
            }
        }
    }

    /** Before step 8: the superstructure's last-loop state and this loop's requests as the shot step's sources. */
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
        m.gateKnown = s.gateKnown;
        m.gatePhaseRad = s.gatePhaseRad;
        m.gateRateRadPerS = s.gateRateRadPerS;
        m.gateFault = s.gateFault;
        m.liftKnown = s.liftKnown;
        m.liftM = s.liftM;
        m.liftSpeedMps = s.liftSpeedMps;
        m.liftMoving = s.lift == SuperState.Lift.MOVING || s.lift == SuperState.Lift.REZERO;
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

    /** Step 8: the shot step, compute-only (G4). */
    private void stepShot() {
        shotSources();
        QbLocalizer q = loc.localizer();
        // the last loop's period is this loop's measured dt (lastLoopS is the last loop's time stamp, not a period: read
        // as a period it blocked every shot after 40 ms of OpMode time; M5 review fix); the logged context, never the timer
        boolean overrun = ctx.dtS * 1e9 > LoopTimer.HARD_OVERRUN_NS;
        double volts = appliedWheelPower * inputs.hub.batteryV;
        shot.update(inputs, state.loc, state.poseValid, state.poseTrusted, q.pinpointLost(), loc.hives(), ctx, overrun,
                volts, state.shot, state.fire);
        // G22: the armed target's tags are preferred; set every loop (two int writes), so a localizer reset never
        // leaves a stale goal
        q.setGoalCell(shot.goalHive(), shot.goalCell());
    }

    /**
     * Step 12: an inline worker (sim, {@code RobotHooks.inlineRebuild}) runs one rebuild chunk while no match OpMode is RUNNING; the result is collected at
     * the next step 3. Replay never runs the worker (the swap comes from the log). AUTONOMY.md 3: while RUNNING it runs
     * plan and path chunks only (up to {@link #INLINE_PLAN_CHUNKS}), so the sim's planner answers in the same loop order
     * every run.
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

    private void stepSuperstructure() {
        outputs.safeDefaults();
        // step 5's localization requests (sent in INIT too: they move nothing)
        outputs.odometry.copyFrom(loc.odometryRequests());
        outputs.imu.copyFrom(loc.imuRequests());
        if (superstructure != null && teleop != null) {
            teleop.fillDock(state, ctx.tS, superstructure.dock);
        }
        sup.update(inputs, state, state.requests, ctx, outputs);
        if (teleop != null) {
            teleop.outputs(inputs, state, ctx, outputs.gamepad, outputs.led);
        }
        if (sup != SuperStep.NONE) {
            SuperState s = state.sup;
            loc.setMechanismZeros(s.turretZeroValid, s.turretZeroRad, s.liftZeroValid, s.liftZeroCounts);
        }
    }

    /** Step 11: the mechanism controllers into the outputs (a throw: {@code PhaseGuard} sends the safe mechanisms). */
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
            outputs.drive.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.POSE_HOLD); // G11: exactly 0, BRAKE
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
                outputs.safeMechanisms();
                parts.turret().applyOutputs(outputs.turret);
                parts.shooter().applyOutputs(outputs.shooter);
                parts.indexer().applyOutputs(outputs.indexer);
                parts.intake().applyOutputs(outputs.intake);
                parts.shovel().applyOutputs(outputs.shovel);
                parts.lift().applyOutputs(outputs.lift);
            }
        }
        parts.odometry().applyOutputs(outputs.odometry);
        parts.imu().applyOutputs(outputs.imu);
        parts.walls().applyOutputs(outputs.walls);
        parts.limelight().applyOutputs(outputs.limelight);
        hooks.world.webcamRequest(inputs, state, outputs.webcam); // AUTONOMY.md 5.3: mode, fps cap, FLOWER box
        parts.webcam().applyOutputs(outputs.webcam);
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
            kinetic.estimator(loc.localizer().estimator()); // send() only here, never in competition mode (12.1)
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
