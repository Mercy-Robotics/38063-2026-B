package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.RearWebcamInputs;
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
 * The world model: ball tracks with priors, robot tracks and the occupancy grid, the HIVE fill belief, the FLOWER beliefs,
 * and the partner preset, all from the logged inputs and this loop's {@link RobotState}, so replay recomputes it bit for
 * bit. It also runs in INIT. No allocation after construction.
 * <p>
 * A webcam frame is placed with the pose at its capture time, and refused if the robot was turning faster than
 * {@link #MAX_TURN_RAD_S}. {@code worldVersion} bumps when anything the planner reads changes.
 */
public final class WorldModel implements WorldStep {
    /** Chance one of our fired balls lands in the up CELL. */
    private static final double VOLLEY_HIT_P = 0.9;
    /** Frames captured above this turn rate are not used. */
    private static final double MAX_TURN_RAD_S = StrictMath.toRadians(120.0);
    /** Webcam frame-rate caps. */
    private static final int FPS_COLLECT = 30;
    private static final int FPS_IDLE = 30;
    /** The mouth point: this far ahead of the front face. */
    public static final double MOUTH_AHEAD_M = 0.05;
    /** A pickup within this of the mouth removes that ball track. */
    private static final double PICKUP_RADIUS_M = 0.35;
    /** A pickup with the mouth this close to a FLOWER axis is a FLOWER pull; farther with the shovel docked. */
    private static final double PULL_RADIUS_M = 0.40;
    private static final double PULL_RADIUS_SHOVEL_M = 0.65;
    /** The camera counts as running while a frame came within this. */
    private static final double CAMERA_ACTIVE_S = 0.5;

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
    private final FlowerCheck flowerCheck;
    private final FlowerAlign flowerAlign;
    /**
     * On unless {@code Pit.DISABLE_FLOWER_CHECK}. The check counts yellow pixels, so turn it off where a FLOWER pipe is
     * yellow (Team Update 15 allows it): an empty FLOWER could read as full.
     */
    private boolean flowerCheckOn;
    private final int sNoFlowerCheck;
    private final Priors priors;
    private final PartnerPreset fixedPreset;
    private final int sPreset;
    /** Null until attached: no TIP is seen. */
    private HiveModel hives;

    private boolean started;
    private boolean initialized;
    private boolean red = true;
    private PartnerPreset preset;
    private MatchInputs.Phase lastPhase = MatchInputs.Phase.INIT;
    private double startTS;
    private double lastTS = Double.NaN;
    private double matchS;
    private long lastFrameKey = Long.MIN_VALUE;
    private long lastRearKey = Long.MIN_VALUE;
    private double lastRearTS = Double.NEGATIVE_INFINITY;
    private long lastCaptureNs;
    private double lastFrameTS = Double.NEGATIVE_INFINITY;
    private boolean ballsCarried;
    private int lastHeld = -1;
    private int lastLaunch = -1;
    private long lastTipsOur;
    private long lastTipsTheir;
    private boolean lastAudTheir;
    private long teleopTips;
    private long signature = Long.MIN_VALUE;
    private final double[] pose = new double[4];
    private final double[] uv = new double[2];
    private final double[] lens = new double[2];

    /** A world on the tuning view {@code view} (null: a snapshot of the defaults) with the configured webcam. */
    public WorldModel(TuningView view) {
        this(view, null, null, null);
    }

    /** A fresh world on the default tuning with a fixed partner preset. */
    public WorldModel(PartnerPreset partner) {
        this(null, null, null, partner);
    }

    /**
     * A world on {@code view} (null: defaults) seeing through {@code camera} (null: the configured one), with a fixed
     * partner preset (null: the {@code World.PARTNER_PRESET} tunable).
     */
    public WorldModel(TuningView view, CameraModel camera, PartnerPreset fixedPreset) {
        this(view, camera, null, fixedPreset);
    }

    /** As above, with the rear webcam's model (null: the configured one). */
    public WorldModel(TuningView view, CameraModel camera, CameraModel rear, PartnerPreset fixedPreset) {
        this.ownView = view != null ? view : new TuningShadow();
        this.camera = camera != null ? camera : CameraModel.fromConfig();
        this.fixedPreset = fixedPreset;
        balls = new BallTracker(this.camera, rear != null ? rear : CameraModel.rearFromConfig());
        free = new FreeSpace(this.camera);
        signs = new SignTracker(this.camera);
        grid = new OccupancyGrid(out.grid);
        flowerCheck = new FlowerCheck(this.camera, flowers);
        flowerAlign = new FlowerAlign(this.camera);
        priors = new Priors(balls);
        sPreset = ownView.slotOf("World.PARTNER_PRESET", 0);
        sNoFlowerCheck = ownView.slotOf("Pit.DISABLE_FLOWER_CHECK", 0);
        flowerCheckOn = !ownView.getBoolean(sNoFlowerCheck);
        beams = new WallEvidence(ownView);
        preset = presetNow(ownView);
        out.partnerPreset = preset;
    }

    @Override
    public void attachHives(HiveModel h) {
        hives = h;
    }

    @Override
    public void writeCarry(FlowerBelief.Carry c, long nowNs) {
        c.valid = started;
        c.writtenNs = nowNs;
        flowers.writeCarry(c);
        c.looseCount = balls.pack(c.looseBalls);
    }

    private PartnerPreset presetNow(TuningView v) {
        return fixedPreset != null ? fixedPreset : PartnerPreset.of(sPreset >= 0 ? v.getInt(sPreset) : 0);
    }

    /** The AUTO kind vote of a robot at field x {@code xM}: partner on our half, opponent on the other (G402). */
    static double halfPrior(boolean red, double xM) {
        boolean ourHalf = red ? xM < StaticMap.MID_M : xM > StaticMap.MID_M;
        return ourHalf ? 0.5 : -0.5;
    }

    @Override
    public void update(Inputs in, RobotState state, LoopContext ctx) {
        TuningView v = state.tuning != null ? state.tuning : ownView;
        MatchInputs match = in.match;
        boolean auto = match.opModeKind == MatchInputs.Kind.AUTO;
        boolean nowRed = match.alliance != Alliance.BLUE;
        PartnerPreset p = presetNow(v);
        flowerCheckOn = !v.getBoolean(sNoFlowerCheck);

        // INIT may change the alliance or the preset; a new INIT is a new match
        MatchInputs.Phase phase = match.phase;
        if (!initialized || (phase == MatchInputs.Phase.INIT
                && (nowRed != red || p != preset || lastPhase != MatchInputs.Phase.INIT))) {
            resetMatch(nowRed, p, ctx.tS);
        }
        if (!auto && phase == MatchInputs.Phase.INIT) {
            flowers.acceptCarry(match.flowersPulled, match.flowersLeft);
            if (match.looseCount >= 0 && !ballsCarried) {
                ballsCarried = true; // AUTO moved the staged balls: what it remembers beats the setup
                balls.unpack(match.looseBalls, match.looseCount, 0.0);
            }
        }
        if (phase == MatchInputs.Phase.RUNNING && !started) {
            started = true;
            startTS = ctx.tS;
        }
        lastPhase = phase;
        matchS = started ? ctx.tS - startTS : 0.0;
        double dt = Double.isNaN(lastTS) ? 0.0 : Math.max(0.0, Math.min(0.25, ctx.tS - lastTS));
        lastTS = ctx.tS;

        if (state.poseValid) {
            poses.add(ctx.nowNs, state.xM, state.yM, state.headingRad, state.omegaRadPerS);
        }

        webcam(in.webcam, state, ctx, auto);
        rearWebcam(in.rearWebcam, state, ctx);
        balls.decay(dt, auto, red, ctx.tS - lastFrameTS < CAMERA_ACTIVE_S, ctx.tS - lastRearTS < CAMERA_ACTIVE_S);
        if (state.poseTrusted) {
            out.swept().cover(state.xM, state.yM, state.headingRad, ctx.tS);
            balls.removeUnder(state.xM, state.yM, state.headingRad, QbConfig.Size.EXTENT_FRONT_M);
        }
        countBalls(state, auto);
        double tagsAgeS = hives != null ? tips(auto, ctx.nowNs) : Double.POSITIVE_INFINITY;
        if (started) {
            hive.tick(matchS, dt, auto, matchS - tagsAgeS);
        }

        robots.predict(dt, ctx.tS);
        beams.update(in.walls, state, v, robots, started && auto, red, ctx.tS);
        robots.publish(out, ctx.tS);
        if (started) {
            flowers.tick(matchS, dt, auto, out);
            priors.tick(matchS, auto, teleopTips);
        }
        grid.decayRow(ctx.loopIndex, ctx.tS);
        publish(ctx);
    }

    /** Uses a new webcam frame, if there is one and its capture pose is known. */
    private void webcam(WebcamInputs w, RobotState state, LoopContext ctx, boolean auto) {
        if (!w.connected || w.frameKey == lastFrameKey || w.captureNs == 0L) {
            return;
        }
        lastFrameKey = w.frameKey;
        lastCaptureNs = w.captureNs;
        if (state.poseValid && poses.at(w.captureNs, pose) && Math.abs(pose[3]) <= MAX_TURN_RAD_S) {
            double age = Math.max(0.0, (ctx.nowNs - w.captureNs) * 1e-9);
            useFrame(w, ctx.tS - age, Math.max(0.0, matchS - age), started && auto);
            lastFrameTS = ctx.tS;
        }
    }

    /** The balls of a new rear frame, if there is one and its capture pose is known. */
    private void rearWebcam(RearWebcamInputs in, RobotState state, LoopContext ctx) {
        WebcamInputs w = in.balls;
        if (!in.present || !w.connected || w.frameKey == lastRearKey || w.captureNs == 0L) {
            return;
        }
        lastRearKey = w.frameKey;
        double age = Math.max(0.0, (ctx.nowNs - w.captureNs) * 1e-9);
        if (age < CAMERA_ACTIVE_S && state.poseValid && poses.at(w.captureNs, pose) && Math.abs(pose[3]) <= MAX_TURN_RAD_S) {
            balls.ingestRear(w, pose[0], pose[1], pose[2], ctx.tS - age, Math.max(0.0, matchS - age), out);
            lastRearTS = ctx.tS;
        }
    }

    /** Balls the ball path counted in (pickups and FLOWER pulls) and fired. */
    private void countBalls(RobotState state, boolean auto) {
        SuperState sup = state.sup;
        if (sup.countKnown) {
            if (lastHeld >= 0) {
                int gained = Math.min(4, sup.heldCount - lastHeld);
                for (int k = 0; k < gained; k++) {
                    pickup(state, sup.shovel);
                }
            }
            lastHeld = sup.heldCount;
        }
        if (lastLaunch >= 0) {
            int fired = Math.min(4, sup.launchCount - lastLaunch);
            for (int k = 0; k < fired; k++) {
                hive.onOurBall(sup.firedPiece != null && sup.firedPiece.isNectar(), VOLLEY_HIT_P, matchS, auto);
            }
        }
        lastLaunch = sup.launchCount;
    }

    /** New TIPs and the HIVE state; returns how long ago the tags last showed ours (s). */
    private double tips(boolean auto, long nowNs) {
        int ours = red ? TagMap.HIVE_RED : TagMap.HIVE_BLUE;
        int theirs = red ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        long tOur = hives.tips(ours);
        for (; lastTipsOur < tOur; lastTipsOur++) {
            boolean upWasAud = hive.ourUpIsAudience();
            hive.onTip(true, upWasAud, matchS, auto);
            if (!auto && started) {
                teleopTips++;
            }
        }
        long tTheir = hives.tips(theirs);
        if (tTheir > lastTipsTheir) {
            hive.onTip(false, lastAudTheir, matchS, auto);
            lastAudTheir = !lastAudTheir;
            lastTipsTheir = tTheir;
        }
        if (hives.confidence(ours) > HiveModel.UNKNOWN) {
            hive.setOurUpIsAudience(hives.audUp(ours));
        }
        if (hives.confident(theirs)) {
            lastAudTheir = hives.audUp(theirs);
        }
        hive.setMidTip(hives.midTip(ours, nowNs));
        return hives.seenAgeS(ours, nowNs);
    }

    private void resetMatch(boolean nowRed, PartnerPreset p, double tS) {
        initialized = true;
        started = false;
        red = nowRed;
        preset = p;
        balls.clear();
        robots.clear();
        beams.clear();
        grid.clear(tS);
        poses.clear();
        hive.reset(red); // red's up CELL starts on the audience side, blue's on the rear
        hive.setPartner(p);
        flowers.reset(red, p);
        flowerAlign.clear();
        ballsCarried = false;
        priors.seedStart(red, p);
        lastHeld = -1;
        lastLaunch = -1;
        teleopTips = 0;
        lastTipsOur = hives != null ? hives.tips(red ? TagMap.HIVE_RED : TagMap.HIVE_BLUE) : 0;
        lastTipsTheir = hives != null ? hives.tips(red ? TagMap.HIVE_BLUE : TagMap.HIVE_RED) : 0;
        lastAudTheir = !red;
        lastFrameTS = Double.NEGATIVE_INFINITY;
        lastRearTS = Double.NEGATIVE_INFINITY;
        out.partnerPreset = p;
    }

    /** One frame at the pose in {@link #pose}; {@code nowS} on the loop clock, {@code stampS} in match time. */
    private void useFrame(WebcamInputs w, double nowS, double stampS, boolean halfPrior) {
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
                // every other bin clears floor (their spacing stays under a cell); every hit counts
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
            double prior = halfPrior ? halfPrior(red, ox) : 0.0;
            robots.observe(ox, free.obsY(k), free.obsSigma(k), free.obsKind(k), prior, nowS);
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
        if (!flowerAlign.read(w, rx, ry, cosH, sinH, pose[3]) && flowerCheckOn) {
            flowerCheck.read(w, rx, ry, cosH, sinH, pose[3], stampS);
        }
    }

    @Override
    public void webcamRequest(Inputs in, RobotState state, WebcamOutputs outCam) {
        outCam.enabled = in.match.phase != MatchInputs.Phase.STOPPED;
        outCam.fpsCap = state.sup.index == SuperState.Index.COLLECTING ? FPS_COLLECT : FPS_IDLE;
        outCam.mode = outCam.enabled ? WebcamOutputs.MODE_FIELD : WebcamOutputs.MODE_OFF;
        outCam.flowerKey = -1;
        outCam.flowerBoxX = 0.0;
        outCam.flowerBoxY = 0.0;
        outCam.flowerBoxW = 0.0;
        outCam.flowerBoxH = 0.0;
        if (outCam.enabled && state.poseValid) {
            if (flowerAlign.request(state, outCam)) {
                outCam.fpsCap = FPS_COLLECT;
            } else if (flowerCheckOn) {
                flowerCheck.request(state, outCam);
            }
        }
    }

    /** One ball counted in: a FLOWER pull if the mouth is at a FLOWER, else a floor pickup near the mouth. */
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
            if (flowers.pollenMean(rel) > 0.0) {
                flowers.onOurPull(rel, matchS);
                return;
            }
        }
        balls.removeNearest(mx, my, PICKUP_RADIUS_M);
    }

    private void publish(LoopContext ctx) {
        balls.publish(out);
        flowers.publish(out);
        flowerAlign.publish(out);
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

    public HiveBelief hive() {
        return hive;
    }

    public FlowerBelief flowers() {
        return flowers;
    }

    public BallTracker balls() {
        return balls;
    }

    public WallEvidence beams() {
        return beams;
    }

    public RobotTracks robots() {
        return robots;
    }
}
