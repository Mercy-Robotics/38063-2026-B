package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.MatchClock;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.TiltState;

/**
 * Step 8 of the loop (ARCHITECTURE.md 5.1; SHOT-PHYSICS.md 9 to 13; M4-PLAN.md 7 step 1): the shot solve and the fire
 * gate, <b>compute-only</b> in M4 (G4): nothing here writes a gate command; {@code FireMachine} (M5) turns a permit into
 * one gate turn.
 * <p>
 * Each loop ({@link #update}):
 * <ol>
 *   <li>{@link ShotParams} from the step-3 tuning view (G14: the solver, check, gate, and aperture read only it);</li>
 *   <li>the surface rebuild rule ({@link ShotSurfaceRebuild}): the logged swap applied at this loop boundary, then the
 *       live trigger values compared, and a practice rebuild posted, resumed, or cancelled; a swapped surface goes to
 *       the solver here, on the loop thread;</li>
 *   <li>{@link ShotInputs} built once from the logged inputs and the localization output, then
 *       {@link ShotInputs#validate validated} (no NaN reaches the solver). An untrusted pose (heading SUSPECT, the
 *       HEADING_DISAGREE hold, Pinpoint lost, or a trust state paths may not run on) is passed as untrusted, so the gate
 *       allows only camera-relative aim (G23). The M5 sources (ball staged and typed, gate crank, lift state, turret and
 *       lift zeros, the hood map, hold fire, the fire mode, and last loop's fire events) come from {@link MechSources},
 *       which {@code Robot} fills from the superstructure; with none wired they stay unknown and fail closed;</li>
 *   <li>{@link WheelSpeedObserver} on the flywheel encoder (the wheel gates read it, never the setpoint);</li>
 *   <li>the target ({@code HiveModel.target}: our up CELL, with this loop's {@link ShotParams} bound to the HIVE model
 *       so its aim bias and arc limits follow the tuning view, G14), and the goal cell {@code Robot} hands the localizer
 *       every loop (G22);</li>
 *   <li>{@link #solveAndGate}: the solver and its check, the rule locks, and the gate in the mode the OpMode kind gives
 *       (AUTO in AUTO, AUTO_SCORE otherwise, the user's preferred TeleOp mode);</li>
 *   <li>the shot alerts of SHOT-PHYSICS.md 9.6, 11.3, and 15: the nudge at its clamp ("Rebuild the shot surface"), the
 *       live aim cross-check disagreeing, and a trim past half its bound ("Refit the shot model").</li>
 * </ol>
 * {@code Robot} keeps one; the shot sim's {@code SolverPolicy} drives {@link #solveAndGate} directly on its own inputs.
 * Allocation-free per loop after construction (a surface swap or a rebuild post allocates on the worker side).
 */
public final class ShotStep {
    /**
     * The practice rebuild's RK4 step (s). SHOT-PHYSICS.md 8.2 allows 4 ms on the hub, but only 2 ms surfaces have passed
     * {@code ShotSurfaceAccuracyTest}, so the hub rebuilds at 2 ms too (about 9 s for all three surfaces at F = 8 [est];
     * docs/m4/handoffs-m4-surface.md) [MEASURE FieldLab].
     */
    public static final double PRACTICE_STEP_S = 0.002;

    /** The INIT line's surface states. */
    public enum SurfaceState { OK, STALE, REBUILDING, FAILED, NOT_LOADED }

    private final ShotParams params;
    private final TuningView view;
    private final ShotInputs in = new ShotInputs();
    private final LaunchModel launch;
    private final ShotUncertainty unc;
    private final ShotTrim trim;
    private final CameraRelativeAim cam;
    private final MovingShotSolver solver;
    private final FireGate gate;
    private final ShotRules rules;
    private final WheelSpeedObserver observer;
    private final ShotSurfaceRebuild rebuild;
    private final ShotSurfaceRebuild.Live live = new ShotSurfaceRebuild.Live();
    private final boolean anySourceGiven;
    private final boolean[] loaded = new boolean[ShotSurfaceRebuild.SLOTS];
    private final Alerts alerts;
    private final int nudgeClampAlert;
    private final int crossCheckAlert;
    private final int refitAlert;

    /** The shot alerts (SHOT-PHYSICS.md 9.6, 11.3, 15) and their texts. */
    public static final String NUDGE_AT_CLAMP = "SHOT_NUDGE_AT_CLAMP";
    public static final String NUDGE_AT_CLAMP_TEXT = "Rebuild the shot surface";
    public static final String CROSS_CHECK = "SHOT_AIM_CROSS_CHECK";
    public static final String CROSS_CHECK_TEXT = "Camera and pose disagree on the aim";
    public static final String REFIT = "SHOT_REFIT_NEEDED";
    public static final String REFIT_TEXT = "Refit the shot model";

    /** The AUTO and TeleOp period lengths (s), from {@link MatchClock} before its start. */
    private final double autoLenS = MatchClock.auto().left(0.0);
    private final double teleLenS = MatchClock.teleop().left(0.0);
    private boolean runningSeen;
    private double runningStartS;
    private int goalHive = -1;
    private int goalCell = -1;
    private boolean goalChanged;
    private FireMode mode = FireMode.AUTO_SCORE;
    /** The superstructure's sources (M5; unknown until {@code Robot} wires them). */
    private final MechSources src = new MechSources();
    private long lastImuSampleNs;
    private double imuPeriodS;
    private long lastWheelSampleNs;
    private boolean replay;
    private long replayBuilds;

    /**
     * @param params   the shot parameters (filled in place from {@code view} each loop; when {@code view} is null they
     *                 are used as given, the sim policy's case)
     * @param view     the step-3 tuning view, or null
     * @param alerts   where the surface alerts are registered (setup)
     * @param worker   the rebuild worker (threaded on the robot, inline in the sim and replay; null: no practice rebuild)
     * @param matchLock {@code MatchLock.MATCH_LOCK}, injected so both branches are tested
     * @param carry    the process-wide rebuild carry (null = a fresh one)
     * @param source   where the committed surfaces come from ({@link ShotSurfaceSource#NONE}: none)
     */
    public ShotStep(ShotParams params, TuningView view, Alerts alerts, ComputeWorker worker, boolean matchLock,
                    ShotSurfaceRebuild.Carry carry, ShotSurfaceSource source) {
        this.params = params;
        this.view = view;
        if (view != null) {
            params.bind(view);
            params.fill(view);
        }
        BallSpec pollen = BallSpec.of(BallType.POLLEN, params);
        BallSpec nectar = BallSpec.of(BallType.OWN_NECTAR, params);
        AirSpec air = AirSpec.of(params);
        this.launch = new LaunchModel(params, pollen, nectar);
        this.rebuild = new ShotSurfaceRebuild(alerts, worker, matchLock, PRACTICE_STEP_S, carry);
        ShotSurfaceSource src = source != null ? source : ShotSurfaceSource.NONE;
        this.anySourceGiven = src != ShotSurfaceSource.NONE;
        ShotSurfaceLoader loader = new ShotSurfaceLoader(alerts);
        for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
            BallSpec b = ShotSurfaceRebuild.slotPiece(s) == ShotParams.POLLEN ? pollen : nectar;
            ShotSurface surface = anySourceGiven ? src.surface(s, loader, b, air) : null;
            loaded[s] = surface != null;
            rebuild.setCommitted(s, surface);
        }
        this.unc = new ShotUncertainty(params);
        this.trim = new ShotTrim(params, matchLock);
        this.cam = new CameraRelativeAim(params);
        this.solver = new MovingShotSolver(params, rebuild.surface(ShotSurfaceRebuild.SLOT_POLLEN),
                rebuild.surface(ShotSurfaceRebuild.SLOT_NECTAR), rebuild.surface(ShotSurfaceRebuild.SLOT_LOB), launch,
                unc, trim, cam);
        this.gate = new FireGate(params);
        this.rules = new ShotRules(params);
        this.observer = new WheelSpeedObserver(params);
        this.alerts = alerts;
        this.nudgeClampAlert = alerts.register(NUDGE_AT_CLAMP, Alerts.Level.WARNING);
        this.crossCheckAlert = alerts.register(CROSS_CHECK, Alerts.Level.WARNING);
        this.refitAlert = alerts.register(REFIT, Alerts.Level.WARNING);
    }

    // ------------------------------------------------------------------------------------------------------ views

    public ShotParams params() {
        return params;
    }

    /** This loop's shot inputs (built by {@link #update}; the sim policy fills its own). */
    public ShotInputs inputs() {
        return in;
    }

    public MovingShotSolver solver() {
        return solver;
    }

    public FireGate gate() {
        return gate;
    }

    public ShotSurfaceRebuild rebuild() {
        return rebuild;
    }

    public ShotTrim trim() {
        return trim;
    }

    public LaunchModel launch() {
        return launch;
    }

    public WheelSpeedObserver observer() {
        return observer;
    }

    /**
     * Replay (the worker never runs): a logged swap is matched by rebuilding the surface here from the logged tuning, at
     * the loop of the swap (SHOT-PHYSICS.md 13). The job was built from the same values (a job whose target moved is
     * dropped before it can swap), so the rebuilt surface has the logged hash and CRC; when it does not,
     * {@code rebuild().swapMisses()} counts it ("surface not bit-identical").
     */
    public void setReplay(boolean on) {
        replay = on;
    }

    /** Surfaces rebuilt by the replay path. */
    public long replayBuilds() {
        return replayBuilds;
    }

    /** The mode the gate was asked in this loop. */
    /** The superstructure's sources: {@code Robot} fills them before each step 8 once a superstructure runs (M5). */
    public MechSources sources() {
        return src;
    }

    public FireMode mode() {
        return mode;
    }

    /** The goal cell for the localizer ({@code QbLocalizer.setGoalCell}); -1, -1 when no target is armed. */
    public int goalHive() {
        return goalHive;
    }

    public int goalCell() {
        return goalCell;
    }

    /** The goal cell changed at this loop's {@link #update}. */
    public boolean goalChanged() {
        return goalChanged;
    }

    /** The surface state for the INIT line. */
    public SurfaceState surfaceState() {
        if (!anySourceGiven) {
            return SurfaceState.NOT_LOADED;
        }
        for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
            if (!loaded[s]) {
                return SurfaceState.FAILED;
            }
        }
        if (rebuild.rebuilding()) {
            return SurfaceState.REBUILDING;
        }
        return rebuild.notApplied() ? SurfaceState.STALE : SurfaceState.OK;
    }

    /** The INIT screen's shot line (M4-PLAN.md 7 step 1). Allocation: only what {@code sb} grows by. */
    public void initLine(StringBuilder sb) {
        sb.append("Shot surface: ");
        switch (surfaceState()) {
            case OK:
                sb.append("OK");
                break;
            case STALE:
                sb.append("stale (WARNING: ").append(ShotSurfaceRebuild.NOT_APPLIED_TEXT).append(')');
                break;
            case REBUILDING:
                sb.append("rebuilding (auto-fire waits)");
                break;
            case FAILED:
                sb.append("failed (MANUAL preset only)");
                break;
            default:
                sb.append("not loaded (MANUAL preset only)");
                break;
        }
        sb.append('\n');
    }

    // ------------------------------------------------------------------------------------------------------- loop

    /**
     * Step 3, live robot and sim only (replay feeds the logged fields): the rebuild's newest result into the logged
     * {@link WorkerInputs} surface fields, which it clears first (so a stale swap never replays twice).
     */
    public void collect(WorkerInputs w) {
        rebuild.collect(w);
    }

    /**
     * One loop's step 8 (see the class comment). {@code out} and {@code fire} are {@code RobotState.shot} and
     * {@code RobotState.fire}.
     *
     * @param pose            the localization output of step 5
     * @param poseValid       {@code RobotState.poseValid} (seeded)
     * @param poseTrusted     {@code RobotState.poseTrusted} (this loop's reading used)
     * @param pinpointLost    the localizer's Pinpoint-lost latch
     * @param lastLoopOverrun the last loop ran past the hard limit (from the logged loop context)
     * @param wheelVolts      the flywheel volts commanded over the last loop (the observer's model input)
     */
    public void update(Inputs io, PoseState pose, boolean poseValid, boolean poseTrusted, boolean pinpointLost,
                       HiveModel hives, LoopContext ctx, boolean lastLoopOverrun, double wheelVolts,
                       ShotSolution out, FireReasons fire) {
        if (view != null) {
            params.fill(view);
        }
        MatchInputs m = io.match;
        boolean running = m.phase == MatchInputs.Phase.RUNNING;
        boolean matchKind = m.opModeKind == MatchInputs.Kind.AUTO || m.opModeKind == MatchInputs.Kind.TELEOP;

        // the rebuild rule: the logged swap at this boundary, then the policy
        live.fill(params, launch);
        if (replay && io.worker.surfaceSwapped) {
            provideReplaySwap(io.worker);
        }
        rebuild.apply(io.worker);
        rebuild.update(running && matchKind, params.surfaceRebuildEnabled, live);
        int swapped = rebuild.swappedSlot();
        if (swapped >= 0) {
            solver.swapSurface(swapped, rebuild.surface(swapped));
        }

        fillInputs(io, pose, poseValid, poseTrusted, pinpointLost, hives, ctx, lastLoopOverrun, wheelVolts);

        // the target and the localizer's goal cell (G22); the HIVE model reads this loop's parameters (G14)
        Alliance alliance = m.alliance;
        hives.setShotParams(params);
        hives.target(alliance, ctx.nowNs, in.target);
        int gh = -1;
        int gc = -1;
        if (in.target.valid && in.target.kind == ShotTarget.KIND_HIVE_CELL && in.target.id >= 0) {
            gh = in.target.id / 2;
            gc = in.target.id % 2;
        }
        goalChanged = gh != goalHive || gc != goalCell;
        goalHive = gh;
        goalCell = gc;

        mode = m.opModeKind == MatchInputs.Kind.AUTO ? FireMode.AUTO
                : src.wired ? src.fireMode : FireMode.AUTO_SCORE;
        if (src.wired) {
            // G8: last loop's FireMachine events, one loop later (step 8 runs before step 9)
            solver.setFeedWindow(src.feedWindowOpen);
            if (src.ballFired) {
                gate.noteFired(src.firedTimeS, in.target, src.firedPiece);
            }
        }
        solveAndGate(alliance, mode, 0.0, out, fire);
        updateAlerts(out);
    }

    /** The shot alerts (edge-triggered, allocation-free). */
    private void updateAlerts(ShotSolution out) {
        boolean clamp = out.feasible && (Math.abs(out.nudgeV) >= params.nudgeMaxVRel
                || Math.abs(out.nudgePsi) >= params.nudgeMaxPsiRad);
        if (clamp) {
            alerts.raise(nudgeClampAlert, NUDGE_AT_CLAMP_TEXT);
        } else {
            alerts.clear(nudgeClampAlert);
        }
        if (!solver.crossCheckAgree) {
            alerts.raise(crossCheckAlert, CROSS_CHECK_TEXT);
        } else {
            alerts.clear(crossCheckAlert);
        }
        if (trim.refitNeeded) {
            alerts.raise(refitAlert, REFIT_TEXT);
        } else {
            alerts.clear(refitAlert);
        }
    }

    /**
     * The solver, its check, the rule locks, and the gate on {@link #inputs()} as filled (target included). Returns the
     * gate's confidence (0 to 100). Shared by {@link #update} and the shot sim's {@code SolverPolicy}.
     */
    public double solveAndGate(Alliance alliance, FireMode fireMode, double minP, ShotSolution out, FireReasons fire) {
        solver.step(in, out);
        FireGate.Context c = gate.ctx;
        c.clear();
        c.ruleLockSub = rules.check(in, alliance, in.target, in.piece, solver.arc.xyz, solver.arc.count);
        c.cameraAim = solver.usedCameraAim;
        c.aimCrossCheckOk = solver.crossCheckAgree;
        c.ringDepthMeasured = FlowerTarget.ringDepthMeasured();
        return gate.evaluate(in, out, fireMode, minP, fire);
    }

    /** Replay: rebuilds the logged swap's surface from the live (logged) values and offers it to the rebuild rule. */
    private void provideReplaySwap(WorkerInputs w) {
        for (int s = 0; s < ShotSurfaceRebuild.SLOTS; s++) {
            ShotSurface c = rebuild.committed(s);
            if (c == null || c.piece() != w.surfacePiece) {
                continue;
            }
            int piece = ShotSurfaceRebuild.slotPiece(s);
            ShotSurface built = ShotSurfaceBuilder.build(c.piece(), live.ball(piece, c.ball()), live.air,
                    live.spinRatio[piece], c.grid(), PRACTICE_STEP_S);
            replayBuilds++;
            if (built.inputHash() == w.surfaceInputHash && built.contentCrc() == w.surfaceContentCrc) {
                rebuild.provideReplaySurface(s, built);
                return;
            }
        }
    }

    /** A new OpMode: the solver, gate, and observer start cold (the surfaces and the rebuild carry stay). */
    public void resetOpMode() {
        solver.reset();
        gate.reset();
        observer.reset(0.0);
        runningSeen = false;
        goalHive = -1;
        goalCell = -1;
        goalChanged = false;
        lastWheelSampleNs = 0L;
        lastImuSampleNs = 0L;
        imuPeriodS = 0.0;
    }

    // --------------------------------------------------------------------------------------------------- inputs

    private void fillInputs(Inputs io, PoseState pose, boolean poseValid, boolean poseTrusted, boolean pinpointLost,
                            HiveModel hives, LoopContext ctx, boolean lastLoopOverrun, double wheelVolts) {
        in.reset();
        double t = ctx.tS;
        in.tNowS = t;

        // pose and motion (LOCALIZATION.md 11.1): the best pose, unslewed
        in.poseValid = poseValid;
        in.xM = pose.xM;
        in.yM = pose.yM;
        in.thetaRad = pose.headingRad;
        in.velocityValid = poseValid && !pinpointLost; // a lost Pinpoint leaves a frozen velocity
        in.vxMps = pose.vxMps;
        in.vyMps = pose.vyMps;
        in.omegaRadPerS = pose.omegaRadps;
        in.axMps2 = pose.axMps2;
        in.ayMps2 = pose.ayMps2;
        double speed = Math.sqrt(pose.vxMps * pose.vxMps + pose.vyMps * pose.vyMps);
        in.velSdMps = params.sigmaVelMps + params.sigmaVelRel * speed;
        in.omegaSdRadPerS = 0.0;
        in.covXX = pose.pXX;
        in.covXY = pose.pXY;
        in.covYY = pose.pYY;
        in.covTT = pose.pHH;
        boolean hold = pose.driveHold; // the HEADING_DISAGREE (or other 6.6) hold
        in.headingSuspect = pose.headingSuspect || hold;
        in.poseTrusted = poseValid && poseTrusted && pose.trust.pathsAllowed() && !in.headingSuspect && !pinpointLost;
        in.fixAgeS = pose.fixAgeS;

        // turret: the Through Bore counts; the zero is TurretZero's (M5), so the angle is not trusted yet
        in.turretValid = io.turret.connected;
        in.turretRad = io.turret.rawCounts / QbConfig.Turret.COUNTS_PER_RAD + (src.wired ? src.turretZeroRad : 0.0);
        in.turretRateRadPerS = io.turret.rawCountsPerS / QbConfig.Turret.COUNTS_PER_RAD;
        in.turretZeroValid = src.wired && src.turretZeroValid;
        in.turretLimitRoomRad = QbConfig.Turret.SOFT_LIMIT_RAD - Math.abs(in.turretRad);
        in.turretAgeS = ageS(ctx.nowNs, io.turret.sampleNs, io.turret.connected);

        // hood: the Axon volts need the HOOD_MAP stamp group (no field yet; M5): feedback not valid
        in.hoodFeedbackValid = src.wired && src.hoodFeedbackValid;
        if (in.hoodFeedbackValid) {
            // last loop's mapped reading (step 9 maps the volts): one loop older than this loop's bulk stamp
            in.hoodRad = src.hoodRad;
            in.hoodRateRadPerS = src.hoodRateRadPerS;
            in.hoodAgeS = ageS(ctx.nowNs, io.shooter.sampleNs, io.shooter.connected) + ctx.dtS;
        }

        // wheel: the observer on the main-shaft encoder (5.4), timed by the bulk read's own stamp, so a repeated stale
        // read is not a new sample and the wheel's age grows (WHEEL_NOT_AT_SPEED / STALE)
        long sampleNs = io.shooter.sampleNs;
        if (io.shooter.connected && sampleNs != 0L && sampleNs > lastWheelSampleNs) {
            boolean first = observer.updates() == 0 || lastWheelSampleNs == 0L;
            double sampleT = t - (ctx.nowNs - sampleNs) * 1e-9;
            observer.update(wheelVolts, io.shooter.wheelCounts, io.shooter.wheelCountsPerS,
                    first ? 1.0e-3 : (sampleNs - lastWheelSampleNs) * 1e-9, sampleT);
            lastWheelSampleNs = sampleNs;
        }
        in.wheelValid = observer.updates() >= 2;
        in.wheelRadPerS = observer.radPerS();
        in.wheelVarRel = observer.varRel();
        // clamped at 0 like every other input age (ageS): a bulk read stamped after the loop start is fresh, not invalid
        in.wheelAgeS = Math.max(0.0, observer.inputAgeS(t));

        // lift: LiftMachine (M5) owns the zero and the state: unknown refuses (G4)
        in.liftKnown = src.wired && src.liftKnown;
        if (in.liftKnown) {
            in.liftM = src.liftM;
            in.liftSpeedMps = src.liftSpeedMps;
            in.liftMoving = src.liftMoving;
        }
        // the ball and the gate crank (IndexMachine, GateCrank; M5)
        if (src.wired) {
            in.ballStaged = src.ballStaged;
            in.piece = src.piece != null ? src.piece : BallType.UNKNOWN;
            in.gateKnown = src.gateKnown;
            in.gatePhaseRad = src.gatePhaseRad;
            in.gateRateRadPerS = src.gateRateRadPerS;
            in.gateFault = src.gateFault;
        }

        // HIVE (HiveModel, M3)
        int hive = io.match.alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        // logged whenever the target can be armed (ASSUMED or CONFIRMED), as HiveModel.target arms it
        in.hiveTiltCode = hives.confidence(hive) > HiveModel.UNKNOWN
                ? (hives.audUp(hive) ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP) : -1;
        in.hiveMidTip = hives.midTip(hive, ctx.nowNs);

        // IMU tilt (TiltWatch, LOCALIZATION.md 6.5); the tilt magnitude stands for both pitch and roll checks
        boolean imuSeen = io.imu.connected && io.imu.sampleNs != 0L;
        if (io.imu.fresh && io.imu.sampleNs != 0L) {
            if (lastImuSampleNs != 0L && io.imu.sampleNs > lastImuSampleNs) {
                imuPeriodS = (io.imu.sampleNs - lastImuSampleNs) * 1e-9;
            }
            lastImuSampleNs = io.imu.sampleNs;
        }
        in.imuValid = imuSeen;
        in.tiltUnknown = pose.tiltState == TiltState.TILT_UNKNOWN;
        in.pitchRad = pose.tiltRad;
        in.rollRad = 0.0;
        in.imuFast = pose.imuBurst;
        in.tiltRateRadPerS = pose.imuBurst ? pose.tiltRateRadPerS : 0.0;
        in.tiltRateWindowFull = false; // the burst window is TiltWatch's; unknown here, so a burst refuses (S2)
        in.imuAgeS = ageS(ctx.nowNs, io.imu.sampleNs, imuSeen);
        in.imuReadPeriodS = imuPeriodS;

        // timing and health
        in.readToWriteS = io.timing.readToWriteS;
        in.pwmFrameS = params.servoFrameS;
        in.loopOverrun = lastLoopOverrun;
        in.ehLost = io.hub.ehLink == HubInputs.Link.LOST_FINAL;
        in.batteryV = io.hub.batteryV;
        in.batteryValid = io.hub.batteryV > 0.0;

        // run B's release speed (9.6): the observer run forward over the solver's tau with last loop's volts (the
        // longer piece tau while the head is untyped) plus the sample's age
        double tauS = in.piece == BallType.POLLEN ? solver.tau(in, ShotParams.POLLEN)
                : in.piece != null && in.piece.isNectar() ? solver.tau(in, ShotParams.NECTAR)
                : Math.max(solver.tau(in, ShotParams.POLLEN), solver.tau(in, ShotParams.NECTAR));
        double age = in.wheelAgeS >= 0.0 && in.wheelAgeS < 1.0 ? in.wheelAgeS : 0.0;
        in.wheelAtReleaseRadPerS = in.wheelValid ? observer.predictAtRelease(wheelVolts, tauS + age) : 0.0;

        // driver and match
        in.holdFire = src.wired && src.holdFire; // the D-pad-left hold (Requests, M5)
        MatchInputs m = io.match;
        in.matchPhaseCode = m.phase.ordinal();
        in.opModeKindCode = m.opModeKind.ordinal();
        in.timeLeftS = timeLeft(m, t);
        in.surfaceRebuilding = rebuild.rebuilding();
        in.validate();
    }

    private double timeLeft(MatchInputs m, double t) {
        if (m.phase == MatchInputs.Phase.RUNNING) {
            if (!runningSeen) {
                runningSeen = true;
                runningStartS = t;
            }
        } else if (m.phase == MatchInputs.Phase.INIT) {
            runningSeen = false;
        }
        double len = m.opModeKind == MatchInputs.Kind.AUTO ? autoLenS : teleLenS;
        if (!runningSeen) {
            return len;
        }
        return Math.max(0.0, len - Math.max(0.0, t - runningStartS));
    }

    private static double ageS(long nowNs, long sampleNs, boolean present) {
        if (!present || sampleNs == 0L) {
            return ShotInputs.MISSING_AGE_S;
        }
        double a = (nowNs - sampleNs) * 1e-9;
        return a < 0.0 ? 0.0 : a;
    }
}
