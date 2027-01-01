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
import org.firstinspires.ftc.teamcode.io.IndexerPowerLimit;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WorkerInputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.TiltState;

/**
 * Step 8 of the loop: the shot solve and the fire gate. It commands nothing; {@code FireMachine} turns a permit into
 * one gate turn. Every input is logged, and a source that is not wired stays unknown and refuses. Allocation-free after
 * construction, except a replayed surface swap.
 */
public final class ShotStep {
    /** Fire held: the robot stops about this much of its speed farther on (s). */
    private static final double STOP_S = 0.15;
    /**
     * The practice rebuild's RK4 step (s): the largest step that passes {@code ShotSurfaceAccuracyTest}. MEASURE the
     * rebuild time on the hub.
     */
    public static final double PRACTICE_STEP_S = 0.002;

    static final int AHEAD_PERIOD = 4;

    public enum SurfaceState { OK, STALE, REBUILDING, FAILED, NOT_LOADED }

    private final ShotParams params;
    private final TuningView view;
    private final ShotInputs in = new ShotInputs();
    private final LaunchModel launch;
    private final ShotTrim trim;
    private final MovingShotSolver solver;
    private final MovingShotSolver aheadSolver;
    private int aheadLoops;
    private final FireGate gate;
    private final CellCount cells = new CellCount();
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

    public static final String NUDGE_AT_CLAMP = "SHOT_NUDGE_AT_CLAMP";
    public static final String NUDGE_AT_CLAMP_TEXT = "Rebuild the shot surface";
    public static final String CROSS_CHECK = "SHOT_AIM_CROSS_CHECK";
    public static final String CROSS_CHECK_TEXT = "Camera and pose disagree on the aim";
    public static final String REFIT = "SHOT_REFIT_NEEDED";
    public static final String REFIT_TEXT = "Refit the shot model";

    private final double autoLenS = MatchClock.auto().left(0.0);
    private final double teleLenS = MatchClock.teleop().left(0.0);
    private boolean runningSeen;
    private double runningStartS;
    private int goalHive = -1;
    /**
     * The largest pose sigma for a shot without tags (m): two of them, a HIVE 50 mm off its place, and 60 mm of scatter still
     * leave a NECTAR inside the 508 mm opening.
     */
    private static final double BLIND_SIGMA_M = 0.05;
    private static final double BLIND_HEAD_RAD = Math.toRadians(1.8);
    private boolean limelightDead;
    private int goalCell = -1;
    private final MechSources src = new MechSources();
    private final IndexerPowerLimit indexerLimit = new IndexerPowerLimit();
    private final int slotDirection;
    private long lastImuSampleNs;
    private double imuPeriodS;
    private long lastWheelSampleNs;
    private boolean replay;
    private long replayBuilds;

    /**
     * {@code view}, {@code worker}, {@code carry}, and {@code source} may be null: fixed parameters, no practice
     * rebuild, a fresh carry, and no surfaces. With a view, {@code params} is refilled every loop.
     */
    public ShotStep(ShotParams params, TuningView view, Alerts alerts, ComputeWorker worker, boolean matchLock,
                    ShotSurfaceRebuild.Carry carry, ShotSurfaceSource source) {
        this.params = params;
        this.view = view;
        slotDirection = view == null ? -1 : view.slotOf("Indexer.DIRECTION_VERIFIED", 0);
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
        this.trim = new ShotTrim(params, matchLock);
        this.solver = new MovingShotSolver(params, rebuild.surface(ShotSurfaceRebuild.SLOT_POLLEN),
                rebuild.surface(ShotSurfaceRebuild.SLOT_NECTAR), rebuild.surface(ShotSurfaceRebuild.SLOT_LOB), launch,
                new ShotUncertainty(params), trim, new CameraRelativeAim(params));
        this.aheadSolver = new MovingShotSolver(params, rebuild.surface(ShotSurfaceRebuild.SLOT_POLLEN),
                rebuild.surface(ShotSurfaceRebuild.SLOT_NECTAR), rebuild.surface(ShotSurfaceRebuild.SLOT_LOB), launch,
                new ShotUncertainty(params), trim, null);
        this.gate = new FireGate(params);
        this.rules = new ShotRules(params);
        this.observer = new WheelSpeedObserver(params);
        this.alerts = alerts;
        this.nudgeClampAlert = alerts.register(NUDGE_AT_CLAMP, Alerts.Level.WARNING);
        this.crossCheckAlert = alerts.register(CROSS_CHECK, Alerts.Level.WARNING);
        this.refitAlert = alerts.register(REFIT, Alerts.Level.WARNING);
    }

    public ShotParams params() {
        return params;
    }

    public ShotInputs inputs() {
        return in;
    }

    public MovingShotSolver solver() {
        return solver;
    }

    public CellCount cells() {
        return cells;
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

    /** In replay the worker never runs, so a logged swap rebuilds its surface here from the logged tuning. */
    public void setReplay(boolean on) {
        replay = on;
    }

    public long replayBuilds() {
        return replayBuilds;
    }

    public MechSources sources() {
        return src;
    }

    /** The CELL the localizer favors; -1 with no HIVE target. */
    public int goalHive() {
        return goalHive;
    }

    public int goalCell() {
        return goalCell;
    }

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

    /** Appends the INIT screen's shot line. */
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

    /**
     * Step 3, live and sim only (replay feeds the logged fields): moves the rebuild's result into the logged inputs.
     */
    public void collect(WorkerInputs w) {
        rebuild.collect(w);
    }

    /** One loop. {@code wheelVolts} is the flywheel voltage commanded over the last loop. */
    public void update(Inputs io, PoseState pose, boolean poseValid, boolean poseTrusted, boolean pinpointLost,
                       HiveModel hives, LoopContext ctx, boolean lastLoopOverrun, double wheelVolts,
                       ShotSolution out, FireReasons fire) {
        if (view != null) {
            params.fill(view);
        }
        MatchInputs m = io.match;
        boolean running = m.phase == MatchInputs.Phase.RUNNING;
        boolean matchKind = m.opModeKind == MatchInputs.Kind.AUTO || m.opModeKind == MatchInputs.Kind.TELEOP;

        // the logged surface swap first, then the rebuild policy
        live.fill(params, launch);
        if (replay && io.worker.surfaceSwapped) {
            provideReplaySwap(io.worker);
        }
        rebuild.apply(io.worker);
        rebuild.update(running && matchKind, params.surfaceRebuildEnabled, live);
        int swapped = rebuild.swappedSlot();
        if (swapped >= 0) {
            solver.swapSurface(swapped, rebuild.surface(swapped));
            aheadSolver.swapSurface(swapped, rebuild.surface(swapped));
        }

        fillInputs(io, pose, poseValid, poseTrusted, pinpointLost, hives, ctx, lastLoopOverrun, wheelVolts);

        Alliance alliance = m.alliance;
        hives.setShotParams(params);
        hives.target(alliance, ctx.nowNs, in.target);
        boolean cell = in.target.valid && in.target.kind == ShotTarget.KIND_HIVE_CELL && in.target.id >= 0;
        goalHive = cell ? in.target.id / 2 : -1;
        goalCell = cell ? in.target.id % 2 : -1;

        FireMode mode = m.opModeKind == MatchInputs.Kind.AUTO ? FireMode.AUTO
                : src.wired ? src.fireMode : FireMode.AUTO_SCORE;
        boolean next = false;
        if (src.wired) {
            // FireMachine runs after this step, so these events are from last loop
            if (src.ballFired) {
                gate.noteFired(src.firedTimeS, in.target, src.firedPiece);
            }
            next = countCells(m, hives, alliance, mode, out.tofS, ctx.nowNs);
            solver.setFeedWindow(src.feedWindowOpen || gate.stillVolley(in));
        }
        solveAndGate(alliance, mode, 0.0, out, fire);
        out.nextCell = next;
        updateAlerts(out);
    }

    /**
     * After {@link #update}: the shot from the spot of a planned drive, at rest there, with the lift at the end of its
     * travel it is going to. Solved every {@link #AHEAD_PERIOD} loops, as the spot stands still.
     */
    public void ahead(ShotSolution out) {
        if (!src.wired || !src.ahead || !in.poseValid) {
            if (aheadLoops > 0) {
                aheadSolver.reset();
                aheadLoops = 0;
            }
            out.clear();
            return;
        }
        if (aheadLoops++ % AHEAD_PERIOD != 0) {
            return;
        }
        double x = in.xM;
        double y = in.yM;
        double th = in.thetaRad;
        double vx = in.vxMps;
        double vy = in.vyMps;
        double w = in.omegaRadPerS;
        double ax = in.axMps2;
        double ay = in.ayMps2;
        double liftM = in.liftM;
        BallType piece = in.piece;
        if (piece == null || piece == BallType.UNKNOWN) {
            in.piece = BallType.POLLEN; // the likely one; the solver scores the lift only for a known ball
        }
        in.xM = src.aheadXM;
        in.yM = src.aheadYM;
        in.thetaRad = src.aheadHeadingRad;
        in.vxMps = 0.0;
        in.vyMps = 0.0;
        in.omegaRadPerS = 0.0;
        in.axMps2 = 0.0;
        in.ayMps2 = 0.0;
        boolean up = in.liftMoving ? in.liftSpeedMps > -params.liftMovingMps : KickerFeed.raised(liftM);
        in.liftM = up ? QbConfig.Lift.SOFT_HIGH_M : QbConfig.Lift.SOFT_LOW_M;
        aheadSolver.adviseLift();
        aheadSolver.solve(in, out);
        in.xM = x;
        in.yM = y;
        in.thetaRad = th;
        in.vxMps = vx;
        in.vyMps = vy;
        in.omegaRadPerS = w;
        in.axMps2 = ax;
        in.ayMps2 = ay;
        in.liftM = liftM;
        in.piece = piece;
    }

    /** Counts our balls into the up CELL. While a TIP is due or under way, the aim goes to the CELL that comes up next: true then. */
    private boolean countCells(MatchInputs m, HiveModel hives, Alliance alliance, FireMode mode, double lastTofS,
                               long nowNs) {
        if (m.phase == MatchInputs.Phase.INIT) {
            cells.reset(m.opModeKind == MatchInputs.Kind.TELEOP ? m.cellThirds : CellCount.STAGED_THIRDS);
        }
        int hive = alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        cells.blind(limelightDead);
        if (src.ballFired) {
            cells.fired(src.firedPiece, src.firedTimeS, lastTofS);
            if (cells.mayTip()) {
                hives.expectTip(hive, nowNs + (long) ((src.firedTimeS - in.tNowS + lastTofS) * 1e9));
            }
        }
        if (limelightDead && cells.tippedByCount(in.tNowS)) {
            hives.countedTip(hive, nowNs, HiveModel.TIP_WAIT_S - CellCount.NEXT_CELL_S);
            in.hiveMidTip = hives.midTip(hive, nowNs);
        }
        if (hives.confidence(hive) > HiveModel.UNKNOWN) { // before that the side is only a start value, not a TIP
            cells.update(in.tNowS, hives.audUp(hive), in.hiveMidTip, in.tNowS - hives.seenAgeS(hive, nowNs));
        }
        in.tipDue = cells.hold(in.tNowS, m.opModeKind == MatchInputs.Kind.TELEOP, in.timeLeftS);
        if (src.feedWindowOpen || mode.isPreset() || in.target.kind != ShotTarget.KIND_HIVE_CELL) {
            return false; // the last ball is still leaving, or the driver may fire a preset at the up CELL
        }
        if (cells.aimAtOther(in.tNowS, in.tipDue)) {
            in.target.toOtherCell();
            in.target.valid = true;
            return true;
        } else if (in.hiveMidTip && cells.flipped()) {
            in.target.valid = true; // the new up CELL still settles: aim now, fire when it rests
            return true;
        }
        return false;
    }

    private void updateAlerts(ShotSolution out) {
        boolean clamp = out.feasible && (Math.abs(out.nudgeV) >= params.nudgeMaxVRel
                || Math.abs(out.nudgePsi) >= params.nudgeMaxPsiRad);
        setAlert(nudgeClampAlert, clamp, NUDGE_AT_CLAMP_TEXT);
        setAlert(crossCheckAlert, !solver.crossCheckAgree, CROSS_CHECK_TEXT);
        setAlert(refitAlert, trim.refitNeeded, REFIT_TEXT);
    }

    private void setAlert(int id, boolean on, String text) {
        if (on) {
            alerts.raise(id, text);
        } else {
            alerts.clear(id);
        }
    }

    /**
     * The solver, the rule locks, and the gate on {@link #inputs()}. Returns the confidence (0 to 100). The shot sim
     * calls this directly.
     */
    public double solveAndGate(Alliance alliance, FireMode fireMode, double minP, ShotSolution out, FireReasons fire) {
        solver.step(in, out);
        FireGate.Context c = gate.ctx;
        c.clear();
        c.ruleLockSub = rules.check(in, alliance, in.target, in.piece, solver.arc.xyz, solver.arc.count);
        c.cameraAim = solver.usedCameraAim;
        c.aimCrossCheckOk = solver.crossCheckAgree;
        return gate.evaluate(in, out, fireMode, minP, fire);
    }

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

    /** A new OpMode starts cold; the surfaces and the rebuild carry stay. */
    public void resetOpMode() {
        solver.reset();
        aheadSolver.reset();
        aheadLoops = 0;
        gate.reset();
        observer.reset(0.0);
        runningSeen = false;
        goalHive = -1;
        goalCell = -1;
        lastWheelSampleNs = 0L;
        lastImuSampleNs = 0L;
        imuPeriodS = 0.0;
    }

    private void fillInputs(Inputs io, PoseState pose, boolean poseValid, boolean poseTrusted, boolean pinpointLost,
                            HiveModel hives, LoopContext ctx, boolean lastLoopOverrun, double wheelVolts) {
        in.reset();
        double t = ctx.tS;
        in.tNowS = t;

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
        in.covXX = pose.pXX;
        in.covXY = pose.pXY;
        in.covYY = pose.pYY;
        in.covTT = pose.pHH;
        in.headingSuspect = pose.headingSuspect || pose.driveHold;
        in.poseTrusted = poseValid && poseTrusted && pose.trust.pathsAllowed() && !in.headingSuspect && !pinpointLost;
        limelightDead = !io.limelight.connected;
        in.fixAgeS = pose.fixAgeS;
        if (limelightDead) { // no fix can come: odometry and lasers hold the pose, and its sigma, which grows with every meter, is the limit
            in.poseTrusted = poseValid && poseTrusted && !in.headingSuspect && !pinpointLost
                    && pose.positionSigmaM() <= BLIND_SIGMA_M && pose.headingSigmaRad() <= BLIND_HEAD_RAD;
            in.fixAgeS = in.poseTrusted ? 0.0 : pose.fixAgeS;
        }

        in.turretValid = io.turret.connected;
        in.turretRad = io.turret.rawCounts / QbConfig.Turret.COUNTS_PER_RAD + (src.wired ? src.turretZeroRad : 0.0);
        in.turretRateRadPerS = io.turret.rawCountsPerS / QbConfig.Turret.COUNTS_PER_RAD;
        in.turretZeroValid = src.wired && src.turretZeroValid;
        in.turretAgeS = ageS(ctx.nowNs, io.turret.sampleNs, io.turret.connected);

        in.hoodFeedbackValid = src.wired && src.hoodFeedbackValid;
        if (in.hoodFeedbackValid) {
            // last loop's mapped reading, so one loop older than this bulk read
            in.hoodRad = src.hoodRad;
            in.hoodRateRadPerS = src.hoodRateRadPerS;
            in.hoodAgeS = ageS(ctx.nowNs, io.shooter.sampleNs, io.shooter.connected) + ctx.dtS;
        }

        // The bulk read's own stamp: a repeated stale read is not a new sample, so the wheel's age grows.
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
        // a bulk read stamped after the loop start is fresh
        in.wheelAgeS = Math.max(0.0, observer.inputAgeS(t));

        in.liftKnown = src.wired && src.liftKnown;
        if (in.liftKnown) {
            in.liftM = src.liftM;
            in.liftSpeedMps = src.liftSpeedMps;
            in.liftMoving = src.liftMoving;
        }
        if (src.wired) {
            in.ballStaged = src.ballStaged;
            in.piece = src.piece != null ? src.piece : BallType.UNKNOWN;
            in.gateKnown = src.gateKnown;
            in.gatePhaseRad = src.gatePhaseRad;
            in.gateRateRadPerS = src.gateRateRadPerS;
            in.gateFault = src.gateFault;
        }

        int hive = io.match.alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        in.hiveTiltCode = hives.confidence(hive) > HiveModel.UNKNOWN
                ? (hives.audUp(hive) ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP) : -1;
        in.hiveMidTip = hives.midTip(hive, ctx.nowNs);

        // the tilt magnitude stands for both pitch and roll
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
        in.imuFast = pose.imuBurst;
        in.tiltRateRadPerS = pose.imuBurst ? pose.tiltRateRadPerS : 0.0;
        in.tiltRateWindowFull = false; // not known here, so an IMU burst refuses
        in.imuAgeS = ageS(ctx.nowNs, io.imu.sampleNs, imuSeen);
        in.imuReadPeriodS = imuPeriodS;

        in.readToWriteS = io.timing.readToWriteS;
        in.pwmFrameS = params.servoFrameS;
        in.loopOverrun = lastLoopOverrun;
        in.ehLost = io.hub.ehLink != HubInputs.Link.LINK_OK;
        in.batteryV = io.hub.batteryV;
        in.batteryValid = io.hub.batteryV > 0.0;
        indexerLimit.directionVerified = view == null || view.getBoolean(slotDirection);
        indexerLimit.update(t, io.hub);
        in.feedFrac = in.batteryValid ? indexerLimit.feedFrac(io.hub.batteryV) : 1.0;

        // The speed at the release: the observer run forward with last loop's volts over tau (the longer one while the
        // head ball is untyped) plus the sample's age.
        double tauS = in.piece == BallType.POLLEN ? solver.release.tau(in, ShotParams.POLLEN)
                : in.piece != null && in.piece.isNectar() ? solver.release.tau(in, ShotParams.NECTAR)
                : Math.max(solver.release.tau(in, ShotParams.POLLEN), solver.release.tau(in, ShotParams.NECTAR));
        double age = in.wheelAgeS >= 0.0 && in.wheelAgeS < 1.0 ? in.wheelAgeS : 0.0;
        in.wheelAtReleaseRadPerS = in.wheelValid ? observer.predictAtRelease(wheelVolts, tauS + age) : 0.0;

        in.holdFire = src.wired && src.holdFire;
        if (in.holdFire && poseValid) {
            // no shot leaves before the robot stops: aim from there, without the lead of a shot on the move
            in.xM += in.vxMps * STOP_S;
            in.yM += in.vyMps * STOP_S;
            in.thetaRad += in.omegaRadPerS * STOP_S;
            in.vxMps = 0.0;
            in.vyMps = 0.0;
            in.omegaRadPerS = 0.0;
        }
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
