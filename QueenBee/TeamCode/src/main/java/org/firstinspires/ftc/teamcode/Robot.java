package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.DtGuard;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.core.PhaseGuard;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.drive.SticksDrive;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.Parts;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.firstinspires.ftc.teamcode.localization.OdometryOnlyPose;
import org.firstinspires.ftc.teamcode.telemetry.Publisher;

/**
 * One robot, any world (ARCHITECTURE.md 5.1, 6.3; the template's name, Queen Bee's contents). {@link #update()} runs the
 * 17 steps of 5.1 in order, each inside {@link PhaseGuard} and timed by {@link LoopTimer}:
 * <ol>
 *   <li>clock read once and {@link DtGuard};</li>
 *   <li>{@code HubIO.beginLoop} (bulk clears, G12);</li>
 *   <li>the read phase in a fixed order, then timing, the tuning diff, and the worker copy into {@link Inputs};</li>
 *   <li>{@code InputRecorder.recordInputs};</li>
 *   <li>{@link OdometryOnlyPose} (G14; {@code QbLocalizer} in M3);</li>
 *   <li>match phase and the loops since START (the game model grows in M3 to M6);</li>
 *   <li>{@code IntentSource};</li>
 *   <li>(shot solve, M4);</li>
 *   <li>safe defaults for every output;</li>
 *   <li>{@code DriveStep} ({@link SticksDrive} after a drive-step exception);</li>
 *   <li>(mechanism controllers, M5);</li>
 *   <li>(worker posts, M7);</li>
 *   <li>the write phase in a fixed order, then at most one slow write;</li>
 *   <li>{@code InputRecorder.recordOutputs};</li>
 *   <li>{@link Publisher};</li>
 *   <li>{@code KineticPort.loop()}, once, last;</li>
 *   <li>{@link LoopTimer} end of loop.</li>
 * </ol>
 * <b>Nothing moves in INIT</b> (5.1, G18): while the match phase is INIT, step 13 sends only zero drive power, the LED,
 * and the non-actuator requests (odometry and IMU requests, wall pacing, pipeline choices, rumble); no mechanism IO is
 * written. <b>Staggered enables at START</b> (7.2): the first RUNNING loop sends drive and turret; the second adds the
 * servos (hood, gate, visor, shovel) with the flywheel, intake, and indexer motors held at 0; the third adds the
 * flywheel, intake, indexer, and lift powers. After STOP every IO is sent its safe output.
 * <p>
 * Only {@code Robot}, {@code telemetry}, and {@code logging} read {@link LoopTimer} and {@link TxCounter} (G24); a
 * timing value a decision needs reaches it through the logged {@code TimingInputs}. The loop allocates nothing.
 */
public final class Robot {
    private static final LoopSection[] SECTIONS = LoopSection.values();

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
    private final OdometryOnlyPose pose = new OdometryOnlyPose();
    private final SticksDrive sticks = new SticksDrive();

    private final int driveNanAlert;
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
    /** The seed request number step 5 last applied. */
    private int seedAppliedSeq;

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
        this.tuning = new TuningShadow();
        this.publisher = new Publisher(this.kinetic);
        driveNanAlert = alerts.register("DRIVE_NAN", Alerts.Level.ERROR);
        longGapAlert = alerts.register("LONG_GAP", Alerts.Level.WARNING);
        loopOverrunAlert = alerts.register("LOOP_OVERRUN", Alerts.Level.WARNING);
        outputs.safeDefaults();
        outputs.drive.resetOpMode();
        state.tuning = tuning;

        steps[LoopSection.CLOCK.ordinal()] = this::stepClock;
        steps[LoopSection.BULK_CLEAR.ordinal()] = this::stepBulkClear;
        steps[LoopSection.READ.ordinal()] = this::stepRead;
        steps[LoopSection.RECORD_INPUTS.ordinal()] = this::stepRecordInputs;
        steps[LoopSection.FUSION.ordinal()] = this::stepFusion;
        steps[LoopSection.GAME_MODEL.ordinal()] = this::stepGameModel;
        steps[LoopSection.INTENT.ordinal()] = this::stepIntent;
        steps[LoopSection.SHOT.ordinal()] = this::stepNothing;
        steps[LoopSection.SUPERSTRUCTURE.ordinal()] = this::stepSuperstructure;
        steps[LoopSection.DRIVE.ordinal()] = this::stepDrive;
        steps[LoopSection.MECHANISMS.ordinal()] = this::stepNothing;
        steps[LoopSection.WORKER_POST.ordinal()] = this::stepNothing;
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

    /** The OpMode stopped: Kinetic's command clock is released. */
    public void stop() {
        kinetic.afterOpMode();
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

    private void stepNothing() {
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
        }
    }

    private void stepRecordInputs() {
        if (recorderOn) {
            hooks.recorder.recordInputs(ctx, inputs);
        }
    }

    private void stepFusion() {
        MatchInputs m = inputs.match;
        if (m.seedSeq != seedAppliedSeq) {
            seedAppliedSeq = m.seedSeq;
            if (m.seedSeq != 0) {
                pose.requestSeed(m.seedXM, m.seedYM, m.seedHeadingRad);
            }
        }
        pose.update(inputs.odometry, ctx);
        state.xM = pose.xM();
        state.yM = pose.yM();
        state.headingRad = pose.headingRad();
        state.vxMPerS = pose.vxMPerS();
        state.vyMPerS = pose.vyMPerS();
        state.omegaRadPerS = pose.omegaRadPerS();
        state.poseValid = pose.valid();
        state.poseUsedThisLoop = pose.usedThisLoop();
        state.poseSeededThisLoop = pose.seededThisLoop();
        state.poseSeededLoop = pose.seededLoop();
        // Trusted only on a loop whose reading was used: a held pose (not READY, a bad read, a dropout) is never
        // followed (AUTO-SPIN 6.1 "Pedro must never act on a bad read"; LOCALIZATION.md 6.6.3).
        state.poseTrusted = pose.valid() && pose.usedThisLoop();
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
    }

    private void stepIntent() {
        hooks.intent.update(inputs, ctx);
    }

    private void stepSuperstructure() {
        outputs.safeDefaults();
    }

    private void stepDrive() {
        if (guard.sticksOnly()) {
            sticks.step(inputs, state, ctx, outputs.drive);
        } else {
            hooks.drive.step(inputs, state, ctx, outputs.drive);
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
        parts.webcam().applyOutputs(outputs.webcam);
        parts.led().applyOutputs(outputs.led);
        parts.gamepads().applyOutputs(outputs.gamepad);
        slowWrites.runOne();
    }

    private void stepRecordOutputs() {
        if (recorderOn) {
            hooks.recorder.recordDiagnostics(timerOn ? timer : null, slowWrites);
            hooks.recorder.recordOutputs(ctx, outputs);
        }
    }

    private void stepPublish() {
        if (publishOn) {
            publisher.publish(inputs, ctx, timer, tx);
        }
    }

    private void stepKinetic() {
        if (kineticOn) {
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
