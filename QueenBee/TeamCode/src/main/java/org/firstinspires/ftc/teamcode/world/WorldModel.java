package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.BallTracker;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.FreeSpace;
import org.firstinspires.ftc.teamcode.perception.PoseHistory;
import org.firstinspires.ftc.teamcode.perception.SignTracker;
import org.firstinspires.ftc.teamcode.perception.StaticMap;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The world model (AUTONOMY.md 4; lane B): ball tracks with priors, robot tracks and the occupancy grid, the HIVE fill
 * belief, the FLOWER beliefs, and the partner preset, all from the logged inputs and this loop's {@link RobotState}, so
 * replay recomputes it bit for bit. Runs at loop step 6 every loop (INIT too).
 * <p>
 * Per loop: the pose goes into the history; a new webcam frame (a new {@code frameKey}) is placed with the pose at its
 * capture time and, unless the robot turned faster than {@code MAX_TURN_DEG_PER_S}, feeds the ball tracker,
 * the free-space rays (grid and robot observations), the ROBOT SIGN kinds, and a FLOWER check; then out-of-view decay,
 * S2 pickups and FLOWER pulls, our volleys and the TIPs ({@code HiveModel}, attached by the wiring), the beliefs' clocks,
 * the priors, one grid row's decay, and the publish into the {@link WorldTable}. {@link #worldVersion} bumps when
 * anything the planner reads changes.
 * <p>
 * Bounded work: 16 detections (24 sub-detections) x 48 tracks, 32 rays of at most 34 cells, 3 robot tracks, one grid
 * row. Zero allocation after construction ({@code WorldZeroAllocTest}); about 0.15 ms p95 on the hub
 * ({@code WorldBudgetTest}). Tunables come from the step-3 view ({@code RobotState.tuning}).
 */
public final class WorldModel implements WorldStep {
    /** Detection-to-track gate. */
    private static final double BALL_GATE_M = 0.10;
    /** Confidence half-life when in view and not seen. */
    private static final double BALL_IN_VIEW_HALF_LIFE_S = 0.3;
    /** Confidence half-life out of view in TeleOp. */
    private static final double BALL_OUT_OF_VIEW_HALF_LIFE_S = 8.0;
    /** Position uncertainty growth when unseen. */
    private static final double BALL_SIGMA_GROWTH_MPS = 0.05;
    /** Occupancy grid decay half-life. */
    private static final double GRID_HALF_LIFE_S = 2.0;
    /** Ball tracks below this confidence are dropped. */
    private static final double BALL_DROP_CONF = 0.08;
    /** Observation-to-robot-track gate. */
    private static final double ROBOT_GATE_M = 0.6;
    /** An unseen robot track is dropped after this. */
    private static final double ROBOT_LOST_S = 4.0;
    /** A robot track stays published this long after its last sighting. */
    private static final double ROBOT_HOLD_S = 1.0;
    /** Life of a robot track seen only by a wall sensor. */
    private static final double WALL_ROBOT_LIFE_S = 0.5;
    /** Chance one of our fired balls lands in the up CELL. */
    private static final double VOLLEY_HIT_P = 0.9;
    /** Wait after our last release before 'no tip' is believed. */
    private static final double TIP_CONFIRM_S = 1.6;
    /** Partner POLLEN-equivalents per second into our up CELL in TeleOp. */
    private static final double PARTNER_EQ_PER_S = 0.5;
    /** A robot at a FLOWER this long is taken to pull it. */
    private static final double FLOWER_DWELL_S = 2.0;
    /** Time without a check before a FLOWER's state is unknown in TeleOp. */
    private static final double FLOWER_STALE_S = 30.0;
    /** Time from a TIP until its spill prior appears. */
    private static final double SPILL_READY_S = 2.5;
    /** Red-frame x of the partner's first staged pre-load. */
    private static final double P6_DROP_X_M = 0.04;
    /** Red-frame y of the partner's first staged pre-load. */
    private static final double P6_DROP_Y_M = 0.70;
    /** Red-frame direction of the staged row from the first ball. */
    private static final double P6_DROP_HEADING_DEG = 90.0;
    /** Chance a source the partner claims is still there. */
    private static final double CLAIM_AVAIL = 0.1;
    /** P0: share of our FLOWERs' POLLEN believed left for us. */
    private static final double P0_AVAIL = 0.7;
    /** Detections dropped above this turn rate. */
    private static final double MAX_TURN_DEG_PER_S = 120.0;
    /** Farthest range a seen ball may be targeted from. */
    private static final double MAX_TARGET_RANGE_M = 2.3;
    /** Allowed size error versus the expected size at that row. */
    private static final double BALL_SIZE_TOL = 0.45;
    /** How far beyond a wall a detection may project and still count. */
    private static final double FIELD_SLACK_M = 0.08;
    /** Share of each staged POLLEN the pipes leave visible. */
    private static final double FLOWER_VISIBLE_SHARE = 0.6; // MEASURE
    /** Frame-rate cap while collecting. */
    private static final int FPS_COLLECT = 30;
    /** Frame-rate cap when not collecting. */
    private static final int FPS_IDLE = 12;

    /** The mouth point: this far ahead of the front face (m). */
    public static final double MOUTH_AHEAD_M = 0.05;
    /** A pickup within this of the mouth removes that ball track (m). */
    public static final double PICKUP_RADIUS_M = 0.35;
    /** A pickup with the mouth this close to a FLOWER axis is a FLOWER pull (m); farther with the shovel docked. */
    public static final double PULL_RADIUS_M = 0.40;
    public static final double PULL_RADIUS_SHOVEL_M = 0.65;
    /** FLOWER checks between these ranges from the lens (m; AUTONOMY.md 4.4 at the 25 deg mount). */
    public static final double CHECK_MIN_M = 0.5;
    public static final double CHECK_MAX_M = 2.0;
    /**
     * A FLOWER count is used only when the robot turned slower than this at capture (rad/s): the box the processor
     * counted in was asked for a loop or two before, so it still covers the column.
     */
    public static final double CHECK_MAX_TURN_RAD_S = 0.35;
    /** The camera counts as running while a frame came within this (s). */
    public static final double CAMERA_ACTIVE_S = 0.5;

    private final WorldTable out = new WorldTable();
    private final TuningView ownView;
    private final CameraModel camera;
    private final PoseHistory poses = new PoseHistory();
    private final BallTracker balls;
    private final FreeSpace free;
    private final SignTracker signs;
    private final RobotTracks robots = new RobotTracks();
    private final WallEvidence beams;
    private final OccupancyGrid grid;
    private final HiveBelief hive = new HiveBelief();
    private final FlowerBelief flowers = new FlowerBelief();
    private final Priors priors;
    private final PartnerPreset fixedPreset;
    private HiveModel hives;

    // Tunable slots (resolved once).
    private final int sPreset;

    // Match bookkeeping.
    private boolean started;
    private boolean autoMode;
    private boolean initialized;
    private boolean red = true;
    private PartnerPreset preset;
    private MatchInputs.Phase lastPhase = MatchInputs.Phase.INIT;
    private double startTS;
    private double lastTS = Double.NaN;
    private double matchS;
    private long lastFrameKey = Long.MIN_VALUE;
    private long lastCaptureNs;
    private double lastFrameTS = Double.NEGATIVE_INFINITY;
    private int lastHeld = -1;
    private int lastLaunch = -1;
    private long lastTipsOur;
    private long lastTipsTheir;
    private boolean lastAudOur;
    private boolean lastAudTheir;
    private long teleopTips;
    private long frames;
    private long framesUsed;
    private long signature = Long.MIN_VALUE;
    private int checkKey = -1;
    private final double[] pose = new double[4];
    private final double[] uv = new double[2];
    private final double[] lens = new double[2];
    private final double[] box = new double[4];

    /** A world on the tuning view {@code view} (null: a snapshot of the defaults) with the configured webcam. */
    public WorldModel(TuningView view) {
        this(view, null, null);
    }

    /** A fresh world with the INIT partner preset (fixed; the tunable is not read). Setup only. */
    public WorldModel(PartnerPreset partner) {
        this(null, null, partner != null ? partner : PartnerPreset.P0_UNKNOWN);
    }

    /**
     * A world on {@code view} (null: defaults) seeing through {@code camera} (null: {@link CameraModel#fromConfig}),
     * with a fixed partner preset (null: the {@code World.PARTNER_PRESET} tunable). Setup only.
     */
    public WorldModel(TuningView view, CameraModel camera, PartnerPreset fixedPreset) {
        this.ownView = view != null ? view : new TuningShadow();
        this.camera = camera != null ? camera : CameraModel.fromConfig();
        this.fixedPreset = fixedPreset;
        balls = new BallTracker(this.camera);
        free = new FreeSpace(this.camera);
        signs = new SignTracker(this.camera);
        grid = new OccupancyGrid(out.grid);
        priors = new Priors(balls);
        TuningView v = ownView;
        sPreset = v.slotOf("World.PARTNER_PRESET", 0);
        beams = new WallEvidence(v);
        preset = fixedPreset != null ? fixedPreset : PartnerPreset.of(sPreset >= 0 ? v.getInt(sPreset) : 0);
        out.partnerPreset = preset;
    }

    /**
     * Connects the HIVE tilt model (localization's {@code HiveModel}: TIPs, up side, mid-tip). Setup only; without it
     * the world believes the start-of-match up sides and sees no TIP.
     */
    public void attachHives(HiveModel h) {
        hives = h;
    }

    private static int i(TuningView v, int slot, int fallback) {
        return slot >= 0 ? v.getInt(slot) : fallback;
    }

    @Override
    public void update(Inputs in, RobotState state, LoopContext ctx) {
        TuningView v = state.tuning != null ? state.tuning : ownView;
        MatchInputs match = in.match;
        boolean auto = match.opModeKind == MatchInputs.Kind.AUTO;
        autoMode = auto;
        boolean nowRed = match.alliance != Alliance.BLUE;
        PartnerPreset p = fixedPreset != null ? fixedPreset : PartnerPreset.of(i(v, sPreset, 0));

        // ---- match clock and resets (INIT may change the alliance or the preset; a new INIT is a new match)
        MatchInputs.Phase phase = match.phase;
        if (!initialized || (phase == MatchInputs.Phase.INIT
                && (nowRed != red || p != preset || lastPhase != MatchInputs.Phase.INIT))) {
            resetMatch(nowRed, p, v, ctx.tS);
        }
        if (phase == MatchInputs.Phase.RUNNING && !started) {
            started = true;
            startTS = ctx.tS;
        }
        lastPhase = phase;
        matchS = started ? ctx.tS - startTS : 0.0;
        double dt = Double.isNaN(lastTS) ? 0.0 : Math.max(0.0, Math.min(0.25, ctx.tS - lastTS));
        lastTS = ctx.tS;

        balls.setParams(BALL_GATE_M, BALL_IN_VIEW_HALF_LIFE_S, BALL_OUT_OF_VIEW_HALF_LIFE_S, BALL_SIGMA_GROWTH_MPS,
                BALL_DROP_CONF, MAX_TARGET_RANGE_M, BALL_SIZE_TOL, FIELD_SLACK_M);
        robots.setParams(ROBOT_GATE_M, ROBOT_LOST_S);
        robots.setHold(ROBOT_HOLD_S, WALL_ROBOT_LIFE_S);
        grid.setHalfLife(GRID_HALF_LIFE_S);

        if (state.poseValid) {
            poses.add(ctx.nowNs, state.xM, state.yM, state.headingRad, state.omegaRadPerS);
        }

        // ---- a new webcam frame
        WebcamInputs w = in.webcam;
        if (w.connected && w.frameKey != lastFrameKey && w.captureNs != 0L) {
            lastFrameKey = w.frameKey;
            lastCaptureNs = w.captureNs;
            frames++;
            double maxTurn = StrictMath.toRadians(MAX_TURN_DEG_PER_S);
            if (state.poseValid && poses.at(w.captureNs, pose) && Math.abs(pose[3]) <= maxTurn) {
                double age = Math.max(0.0, (ctx.nowNs - w.captureNs) * 1e-9);
                useFrame(w, ctx.tS - age, Math.max(0.0, matchS - age), FLOWER_VISIBLE_SHARE);
                lastFrameTS = ctx.tS;
                framesUsed++;
            }
        }
        boolean cameraActive = ctx.tS - lastFrameTS < CAMERA_ACTIVE_S;
        balls.decay(dt, auto, red, cameraActive);

        // ---- S2 pickups and FLOWER pulls, our volleys
        SuperState sup = state.sup;
        if (sup.countKnown) {
            if (lastHeld >= 0 && sup.heldCount > lastHeld) {
                int gained = Math.min(4, sup.heldCount - lastHeld);
                for (int k = 0; k < gained; k++) {
                    pickup(state, sup.shovel);
                }
            }
            lastHeld = sup.heldCount;
        }
        if (lastLaunch >= 0 && sup.launchCount > lastLaunch) {
            int fired = Math.min(4, sup.launchCount - lastLaunch);
            double hitP = VOLLEY_HIT_P;
            for (int k = 0; k < fired; k++) {
                hive.onOurBall(sup.firedPiece != null && sup.firedPiece.isNectar(), hitP, matchS, auto);
            }
        }
        lastLaunch = sup.launchCount;

        // ---- TIPs and the HIVE state
        boolean tagsWatching = false;
        if (hives != null) {
            int ours = red ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
            int theirs = red ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
            double ready = SPILL_READY_S;
            long tOur = hives.tips(ours);
            if (tOur > lastTipsOur) {
                long newTips = tOur - lastTipsOur;
                for (long k = 0; k < newTips; k++) {
                    boolean upWasAud = hive.ourUpIsAudience();
                    hive.onTip(true, upWasAud, matchS, auto);
                    priors.onTip(red, upWasAud, hive.spillPollen(), hive.spillNectar(), matchS + ready);
                    if (!auto && started) {
                        teleopTips++;
                    }
                }
                lastTipsOur = tOur;
            }
            long tTheir = hives.tips(theirs);
            if (tTheir > lastTipsTheir) {
                hive.onTip(false, lastAudTheir, matchS, auto);
                priors.onTip(!red, lastAudTheir, hive.spillPollen(), hive.spillNectar(), matchS + ready);
                lastAudTheir = !lastAudTheir;
                lastTipsTheir = tTheir;
            }
            if (hives.confident(ours)) {
                hive.setOurUpIsAudience(hives.audUp(ours));
                tagsWatching = true;
            }
            if (hives.confident(theirs)) {
                lastAudTheir = hives.audUp(theirs);
            }
            lastAudOur = hive.ourUpIsAudience();
            hive.setMidTip(hives.midTip(ours, ctx.nowNs));
        }
        if (started) {
            hive.tick(matchS, dt, auto, TIP_CONFIRM_S, PARTNER_EQ_PER_S, tagsWatching);
        }

        // ---- robots, FLOWERs, priors, grid
        robots.predict(dt, ctx.tS);
        beams.update(in.walls, state, v, robots, started && autoMode, red, ctx.tS);
        robots.publish(out, ctx.tS);
        if (started) {
            flowers.tick(matchS, dt, auto, out, FLOWER_DWELL_S, FLOWER_STALE_S, CLAIM_AVAIL);
            priors.tick(matchS, auto, teleopTips);
        }
        grid.decayRow(ctx.loopIndex, ctx.tS);

        publish(ctx);
    }

    private void resetMatch(boolean nowRed, PartnerPreset p, TuningView v, double tS) {
        initialized = true;
        started = false;
        red = nowRed;
        preset = p;
        balls.clear();
        robots.clear();
        beams.clear();
        grid.clear(tS);
        poses.clear();
        // Red starts with its up CELL on the audience side (manual); blue's is the rear one.
        hive.reset(red);
        hive.setPartner(p);
        flowers.reset(red, p, P0_AVAIL);
        priors.seedStart(red, p, CLAIM_AVAIL, P6_DROP_X_M, P6_DROP_Y_M,
                StrictMath.toRadians(P6_DROP_HEADING_DEG), 0.0);
        lastHeld = -1;
        lastLaunch = -1;
        teleopTips = 0;
        lastTipsOur = hives != null ? hives.tips(red ? TagMap.HIVE_RED : TagMap.HIVE_BLUE) : 0;
        lastTipsTheir = hives != null ? hives.tips(red ? TagMap.HIVE_BLUE : TagMap.HIVE_RED) : 0;
        lastAudOur = red;
        lastAudTheir = !red;
        lastFrameTS = Double.NEGATIVE_INFINITY;
        checkKey = -1;
        out.partnerPreset = p;
    }

    /** One frame at the pose in {@link #pose}; {@code nowS} on the loop clock, {@code stampS} in match time. */
    private void useFrame(WebcamInputs w, double nowS, double stampS, double visibleShare) {
        double rx = pose[0];
        double ry = pose[1];
        double cosH = StrictMath.cos(pose[2]);
        double sinH = StrictMath.sin(pose[2]);
        balls.ingest(w, rx, ry, pose[2], nowS, stampS, out);
        if (free.scan(w, rx, ry, cosH, sinH)) {
            double lx = free.lensX();
            double ly = free.lensY();
            grid.beginFrame();
            for (int b = 0; b < FreeSpace.BINS; b++) {
                // Every other bin clears floor (their spacing stays under a cell out to the range cap); every hit counts.
                if (!free.valid(b) || ((b & 1) != 0 && !free.hit(b))) {
                    continue;
                }
                grid.freeRay(lx, ly, free.endX(b), free.endY(b), free.hit(b));
                if (free.hit(b)) {
                    grid.hit(free.endX(b), free.endY(b));
                }
            }
        }
        signs.apply(w, free, red, rx, ry, cosH, sinH);
        robots.beginFrame();
        for (int k = 0; k < free.observationCount(); k++) {
            double ox = free.obsX(k);
            double oy = free.obsY(k);
            double prior = 0.0;
            if (started && autoMode) {
                boolean ourHalf = red ? ox < StaticMap.MID_M : ox > StaticMap.MID_M;
                prior = ourHalf ? 0.5 : -0.5;
            }
            robots.observe(ox, oy, free.obsSigma(k), free.obsKind(k), prior, nowS);
        }
        camera.lensCs(rx, ry, cosH, sinH, lens);
        for (int k = 0; k < robots.size(); k++) {
            if (camera.floorToPixelCs(robots.x(k), robots.y(k), 0.15, rx, ry, cosH, sinH, uv)
                    && CameraModel.inImage(uv[0], uv[1], 8.0)) {
                double ex = robots.x(k) - lens[0];
                double ey = robots.y(k) - lens[1];
                if (ex * ex + ey * ey < FreeSpace.MAX_RANGE_M * FreeSpace.MAX_RANGE_M) {
                    robots.missedInView(k);
                }
            }
        }
        flowerCheck(w, rx, ry, cosH, sinH, stampS, visibleShare);
    }

    /**
     * A FLOWER count from the box the loop asked for, if the frame's box still matches it. Only the bottom slots in view
     * count: fewer yellow balls than slots in view is an exact count (the column drains from the bottom), as many is "at
     * least that many".
     */
    private void flowerCheck(WebcamInputs w, double rx, double ry, double cosH, double sinH, double stampS,
                             double visibleShare) {
        int key = w.flowerKey;
        if (key < 0 || key >= StaticMap.FLOWER_COUNT) {
            return;
        }
        // Replay-safe: the box is recomputed at the capture pose from logged inputs only (not from the request).
        if (Math.abs(pose[3]) > CHECK_MAX_TURN_RAD_S) {
            return;
        }
        int slots = columnBox(key, rx, ry, cosH, sinH, box);
        if (slots <= 0) {
            return;
        }
        double fx = StaticMap.flowerX(key);
        double fy = StaticMap.flowerY(key);
        double depth = camera.depthCs(fx, fy, FieldConfig.PIECE_POLLEN_DIAMETER_M, rx, ry, cosH, sinH);
        if (depth <= 1e-3) {
            return;
        }
        double dPx = camera.fxPx() * FieldConfig.PIECE_POLLEN_DIAMETER_M / depth;
        double perBall = Math.max(1.0, visibleShare * Math.PI / 4.0 * dPx * dPx);
        int count = Math.max(0, Math.min(slots, (int) Math.round(w.flowerYellowPx / perBall)));
        int rel = flowers.relativeIndex(key);
        if (rel < 0) {
            return;
        }
        if (count < slots) {
            flowers.onCheck(rel, count, stampS);
        } else {
            flowers.onCheckAtLeast(rel, slots, stampS);
        }
    }

    /**
     * The image box (center x, y, width, height px) of the bottom slots of FLOWER {@code key}'s staged column that are
     * wholly in view for the robot at (x, y) with heading cosine and sine; returns how many slots (0: none in view, or
     * the FLOWER is outside the check ranges). The column drains from the bottom, so the bottom slots decide RELEASED.
     */
    public int columnBox(int key, double rx, double ry, double cosH, double sinH, double[] outBox) {
        double fx = StaticMap.flowerX(key);
        double fy = StaticMap.flowerY(key);
        camera.lensCs(rx, ry, cosH, sinH, lens);
        double ex = fx - lens[0];
        double ey = fy - lens[1];
        double range = Math.sqrt(ex * ex + ey * ey);
        if (range < CHECK_MIN_M || range > CHECK_MAX_M) {
            return 0;
        }
        double half = FieldConfig.PIECE_POLLEN_DIAMETER_M * 0.5;
        double u0 = Double.POSITIVE_INFINITY;
        double u1 = Double.NEGATIVE_INFINITY;
        double v0 = Double.POSITIVE_INFINITY;
        double v1 = Double.NEGATIVE_INFINITY;
        int slots = 0;
        for (int k = 0; k < StaticMap.FLOWER_SLOTS; k++) {
            double su0 = Double.POSITIVE_INFINITY;
            double su1 = Double.NEGATIVE_INFINITY;
            double sv0 = Double.POSITIVE_INFINITY;
            double sv1 = Double.NEGATIVE_INFINITY;
            boolean ok = true;
            // Corners of slot k's box: a ball's width either side of the axis, its bottom to its top.
            for (int c = 0; c < 8 && ok; c++) {
                double px = fx + ((c & 1) == 0 ? -half : half);
                double py = fy + ((c & 2) == 0 ? -half : half);
                double pz = StaticMap.flowerSlotBottomZ(k + ((c & 4) == 0 ? 0 : 1));
                if (!camera.floorToPixelCs(px, py, pz, rx, ry, cosH, sinH, uv)) {
                    ok = false;
                    break;
                }
                su0 = Math.min(su0, uv[0]);
                su1 = Math.max(su1, uv[0]);
                sv0 = Math.min(sv0, uv[1]);
                sv1 = Math.max(sv1, uv[1]);
            }
            if (!ok || !CameraModel.inImage(su0, sv0, 1.0) || !CameraModel.inImage(su1, sv1, 1.0)) {
                break;
            }
            u0 = Math.min(u0, su0);
            u1 = Math.max(u1, su1);
            v0 = Math.min(v0, sv0);
            v1 = Math.max(v1, sv1);
            slots++;
        }
        if (slots == 0) {
            return 0;
        }
        outBox[0] = 0.5 * (u0 + u1);
        outBox[1] = 0.5 * (v0 + v1);
        outBox[2] = u1 - u0;
        outBox[3] = v1 - v0;
        return slots;
    }

    /**
     * The webcam outputs this world wants (AUTONOMY.md 5.3): the pipeline on (unless {@code ENABLED} is off
     * or the OpMode stopped), the frame-rate cap (collecting or idle), and the FLOWER column box of the FLOWER in check
     * range whose last check is oldest. The integrator calls it before the webcam's outputs are applied. It changes no
     * world state (the world stays a function of the logged inputs). Allocation-free.
     */
    public void webcamRequest(Inputs in, RobotState state, WebcamOutputs outCam) {
        TuningView v = state.tuning != null ? state.tuning : ownView;
        boolean on = in.match.phase != MatchInputs.Phase.STOPPED;
        outCam.enabled = on;
        boolean collecting = state.sup.index == SuperState.Index.COLLECTING;
        outCam.fpsCap = collecting ? FPS_COLLECT : FPS_IDLE;
        outCam.flowerKey = -1;
        outCam.flowerBoxX = 0.0;
        outCam.flowerBoxY = 0.0;
        outCam.flowerBoxW = 0.0;
        outCam.flowerBoxH = 0.0;
        if (!on) {
            outCam.mode = WebcamOutputs.MODE_OFF;
            return;
        }
        outCam.mode = WebcamOutputs.MODE_FIELD;
        if (!state.poseValid) {
            return;
        }
        double cosH = StrictMath.cos(state.headingRad);
        double sinH = StrictMath.sin(state.headingRad);
        int best = -1;
        double oldest = Double.POSITIVE_INFINITY;
        for (int key = 0; key < StaticMap.FLOWER_COUNT; key++) {
            int rel = flowers.relativeIndex(key);
            if (rel < 0 || columnBox(key, state.xM, state.yM, cosH, sinH, box) <= 0) {
                continue;
            }
            double last = flowers.lastCheckS(rel);
            if (last < oldest) {
                oldest = last;
                best = key;
            }
        }
        checkKey = best;
        if (best < 0) {
            return;
        }
        columnBox(best, state.xM, state.yM, cosH, sinH, box);
        outCam.mode = WebcamOutputs.MODE_FLOWER_CHECK;
        outCam.flowerKey = best;
        outCam.flowerBoxX = box[0];
        outCam.flowerBoxY = box[1];
        outCam.flowerBoxW = box[2];
        outCam.flowerBoxH = box[3];
    }

    /** One S2 count gained: a FLOWER pull if the mouth is at a FLOWER, else a floor pickup near the mouth. */
    private void pickup(RobotState state, SuperState.Shovel shovel) {
        double c = StrictMath.cos(state.headingRad);
        double s = StrictMath.sin(state.headingRad);
        double ahead = QbConfig.Size.EXTENT_FRONT_M + MOUTH_AHEAD_M;
        double mx = state.xM + c * ahead;
        double my = state.yM + s * ahead;
        boolean shovelAtFlower = shovel == SuperState.Shovel.DOCK || shovel == SuperState.Shovel.SEAT
                || shovel == SuperState.Shovel.DRAIN || shovel == SuperState.Shovel.HOLD;
        double reach = shovelAtFlower ? PULL_RADIUS_SHOVEL_M : PULL_RADIUS_M;
        int bestKey = -1;
        double best = reach * reach;
        for (int key = 0; key < StaticMap.FLOWER_COUNT; key++) {
            double ex = StaticMap.flowerX(key) - mx;
            double ey = StaticMap.flowerY(key) - my;
            double d2 = ex * ex + ey * ey;
            if (d2 <= best) {
                best = d2;
                bestKey = key;
            }
        }
        if (bestKey >= 0) {
            int rel = flowers.relativeIndex(bestKey);
            if (rel >= 0 && flowers.pollenMean(rel) > 0.0) {
                flowers.onOurPull(rel, matchS);
                return;
            }
        }
        balls.removeNearest(mx, my, PICKUP_RADIUS_M);
    }

    private void publish(LoopContext ctx) {
        balls.publish(out);
        flowers.publish(out);
        hive.copyPmf(out.fillPmf);
        out.midTip = hive.midTip();
        out.allianceTips = hive.allianceTips();
        out.ourUpIsAudience = hive.ourUpIsAudience();
        out.partnerPreset = preset;
        out.frameAgeS = lastCaptureNs != 0L ? Math.max(0.0, (ctx.nowNs - lastCaptureNs) * 1e-9)
                : Double.POSITIVE_INFINITY;
        long sig = out.ballCount;
        sig = sig * 31 + out.robotCount;
        for (int k = 0; k < out.robotCount; k++) {
            sig = sig * 7 + out.robotKind[k].ordinal();
        }
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            sig = sig * 5 + out.flowerState[f].ordinal();
        }
        sig = sig * 131 + out.allianceTips;
        sig = sig * 3 + (out.midTip ? 1 : 0);
        sig = sig * 3 + (out.ourUpIsAudience ? 1 : 0);
        sig = sig * 11 + preset.ordinal();
        sig = sig * 131 + hive.spillSeq();
        if (sig != signature) {
            signature = sig;
            out.worldVersion++;
        }
    }

    @Override
    public WorldView view() {
        return out;
    }

    // ---- reads for the planner, the autonomy, tests, and telemetry

    public HiveBelief hive() {
        return hive;
    }

    public FlowerBelief flowers() {
        return flowers;
    }

    public BallTracker balls() {
        return balls;
    }

    /** The wall-beam robot evidence (logs, tests). */
    public WallEvidence beams() {
        return beams;
    }

    public RobotTracks robots() {
        return robots;
    }

    public OccupancyGrid grid() {
        return grid;
    }

    public CameraModel camera() {
        return camera;
    }

    /** Match seconds since START (0 before). */
    public double matchS() {
        return matchS;
    }

    /** Frames seen and frames used (not refused for turn rate or a missing capture pose). */
    public long frames() {
        return frames;
    }

    public long framesUsed() {
        return framesUsed;
    }

    /** The FLOWER (static map index) the last {@link #webcamRequest} asked to check, or -1. */
    public int checkKey() {
        return checkKey;
    }
}
