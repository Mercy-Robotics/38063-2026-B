package org.firstinspires.ftc.teamcode.localization;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * The tag update (LOCALIZATION.md 8.6 to 8.10): the newest Limelight frame through Queen Bee's gates in the 8.6 order,
 * the HIVE tilt-state fit reported to {@code HiveModel} (8.7), the tag solve ({@link TagSolver}, 8.5), and then either
 * the pinned estimator ({@code est.visionTags} and the 10-argument {@code est.addVision}, at most one per loop), the
 * INIT seed refinement (once, the mean of 5 agreeing FULL frames), or the first lock (3 agreeing FULL frames while
 * LOST, 8.10). The tilt-state fit is cheap (no extra solve): per HIVE, the tags' measured elevations against the
 * elevations both states predict at the predicted pose, its range first corrected by the tags' measured spread when
 * the HIVE shows two or more tags (the spread does not depend on the state), so a 0.3 m pose error cannot confuse the
 * states. Frame F, SI; the estimator takes FTC-frame inches at the boundary. No allocation after construction.
 */
@PortedFrom("skeleton:logic/vision/LimelightTracker.java")
public final class TagUpdate {
    /** The tag tunables (SI), filled from {@code QbTuning.Loc} through the tuning view by {@link QbLocalizer}. */
    public static final class Params {
        public boolean enabled = true;
        /** The AprilTag pipeline index ({@code LL_APRILTAG_PIPELINE}) [VERIFY the Limelight setup]. */
        public int aprilTagPipeline; // VERIFY
        public double maxAgeS = 0.100; // MEASURE
        public double sigmaAngRad = StrictMath.toRadians(0.10);
        public double sigmaMapM = 0.005; // MEASURE
        public double sigmaTimeS = 0.005; // MEASURE
        public double exposureS = 0.004; // MEASURE
        public double sigmaPitchRad = StrictMath.toRadians(0.3);
        public double pitchPerGRad = StrictMath.toRadians(1.5);
        public double posFloorM = 0.015;
        public double headFloorRad = StrictMath.toRadians(0.5);
        public double backlashRad = StrictMath.toRadians(0.8); // MEASURE
        public double fullBaselineM = 0.2286;
        /** A FULL solve with a heading sigma above this is used as XY (8.5 the hard case) [est]. */
        public double fullMaxHeadSigmaRad = StrictMath.toRadians(1.0);
        public double minTagPx = 15.0;
        public double maxRangeM = 3.0;
        public double maxResidRad = StrictMath.toRadians(0.5);
        public double maxCamYawRateRadPerS = StrictMath.toRadians(90.0);
        public double maxTurretRateRadPerS = StrictMath.toRadians(120.0);
        public double reversalHoldS = 0.1;
        public double maxSpeedMps = 1.2;
        public double pitchSolveOffK = 3.0;
        public double tiltMaxRad = StrictMath.toRadians(3.0);
        public boolean headingJumpEnabled;
        public double headingJumpAutoRad = StrictMath.toRadians(4.0);
        public double headingJumpTeleopRad = StrictMath.toRadians(10.0);
        public boolean preferGoalTags;
        public boolean d2GateEnabled;
        public boolean useOpponentHiveTags = true;
        public int firstLockFrames = 3;
        public double firstLockAgreeM = 0.10;
        public double firstLockAgreeRad = StrictMath.toRadians(6.0);
        public double firstLockWindowS = 0.5;
        public double xyHeadingStdRad = 10.0;
        /** 8.10: INIT refinement frames, agreement, and distance from the seed. */
        public int initFrames = 5;
        public double initAgreeM = 0.020;
        public double initAgreeRad = StrictMath.toRadians(1.0);
        public double initSeedM = 0.100;
        /** The footprint may be this far outside the field (8.6 OUT_OF_BOUNDS). */
        public double boundsMarginM = 0.050;
        /** 8.7 fit: a state fits when its mean elevation residual is under this share of the state gap. */
        public double hiveFitShare = 0.3;
        /**
         * Single-CELL creep guard (M3 integration, docs/m3/M3-REPORT.md) [est]: the leaky net correction single-CELL
         * frames of one HIVE may make before the HIVE's mid-tip window opens, and the leak time constant.
         */
        public double creepLimitM = 0.050;
        public double creepTauS = 1.0;
        /**
         * 8.7 fit with one CELL in view: reported only while the believed position sigma is under this (m) [est]; a
         * single row cannot separate its height from the range well enough beyond it (docs/m3 FUSION notes).
         */
        public double hiveSingleCellMaxSigmaM = 0.10;
        /** The camYawResid low-pass (s). */
        public double camResidTauS = 5.0;
    }

    /** What {@link QbLocalizer} passes in each loop besides the frame. */
    public static final class Context {
        /** The estimator's current offset over {@code T o odo} in frame F (m, m, rad), added to every prediction. */
        public double estOffXM;
        public double estOffYM;
        public double estOffHRad;
        /** Trust is LOST (no seed, or the Pinpoint lost): only the first lock may use frames. */
        public boolean lost;
        /** A seed exists (INIT refinement needs one). */
        public boolean seeded;
        /** The seed's sequence number (a new seed re-arms the INIT refinement). */
        public int seedSeq;
        /** Field acceleration magnitude (m/s^2), for the pitch prior. */
        public double accelMps2;
        /** True from the first floor drive (TeleOp or AUTO running); HEADING_JUMP stays off in INIT. */
        public boolean running;
    }

    /** One loop's result. */
    public static final class Out {
        public boolean tried;
        public RejectReason reason = RejectReason.NONE;
        /** Sent to the estimator this loop. */
        public boolean sent;
        /** The estimator accepted it. */
        public boolean accepted;
        public int estDecision = -1;
        public boolean demoted;
        public TagSolver.Mode mode;
        public int tagMask;
        public int tagCount;
        public long captureNs;
        /** Solved pose at capture (frame F). */
        public double xM;
        public double yM;
        public double hRad;
        /** The predicted best heading at capture the frame was solved against (before this frame's update; frame F). */
        public double predHRad;
        /** Std devs sent (frame F). */
        public double sxM;
        public double syM;
        public double sHRad;
        /** A first lock this loop: the pose now (frame F) and its sigmas. */
        public boolean firstLock;
        public double lockXM;
        public double lockYM;
        public double lockHRad;
        /** The INIT refinement went to the estimator this loop. */
        public boolean initRefined;
        public double d2 = Double.NaN;
        public int solves;
        public int iterations;
        public int tagsSolved;

        void clear() {
            tried = false;
            reason = RejectReason.NONE;
            sent = false;
            accepted = false;
            estDecision = -1;
            demoted = false;
            mode = null;
            tagMask = 0;
            tagCount = 0;
            captureNs = 0L;
            firstLock = false;
            initRefined = false;
            d2 = Double.NaN;
            solves = 0;
            iterations = 0;
            tagsSolved = 0;
        }
    }

    private static final int MAX_TAGS_IN_FRAME = LimelightInputs.MAX_TAGS;
    private static final double CHI2_2 = 11.8;
    private static final double CHI2_3 = 14.2;
    private static final double G = 9.80665;

    private final Params p;
    private final CameraChain chain;
    private final TagSolver solver;
    private final Kalman3 k3 = new Kalman3();
    private final TagSolver.TagObs obs = new TagSolver.TagObs();
    private final TagSolver.Noise noise = new TagSolver.Noise();
    private final TagSolver.SolveResult res = new TagSolver.SolveResult();
    private final MechanismHistory.MechSample mech = new MechanismHistory.MechSample();
    private final CameraChain.CamPose cam = new CameraChain.CamPose();
    private final double[] odo3 = new double[3];
    private final double[] pred3 = new double[3];
    private final double[] guess3 = new double[3];
    private final double[] pt3 = new double[3];
    private final double[] ang2 = new double[2];
    private final double[] s9 = new double[9];
    private final double[] sInv9 = new double[9];
    private final double[] nu3 = new double[3];
    private final int[] keep = new int[MAX_TAGS_IN_FRAME];
    private final boolean[] dropped = new boolean[MAX_TAGS_IN_FRAME];
    private final int[] estIds = new int[TagSolver.MAX_TAGS];

    // goal tags (NOT_GOAL_TAG [B]): -1 when no shot is armed
    private int goalHive = -1;
    private int goalCell = -1;

    // first lock ring (implied current poses)
    private final long[] lockT = new long[8];
    private final double[] lockX = new double[8];
    private final double[] lockY = new double[8];
    private final double[] lockH = new double[8];
    private int lockN;

    // INIT refinement ring
    private final double[] initX = new double[8];
    private final double[] initY = new double[8];
    private final double[] initH = new double[8];
    private int initN;
    private int initSeq = -1;
    private boolean initDone;

    private double camResid;
    private boolean camResidInit;
    private long dropNotGoal;

    public TagUpdate(Params params, CameraChain chain) {
        this.p = params;
        this.chain = chain;
        this.solver = new TagSolver(chain);
    }

    /** Forgets the first-lock and refinement frames (a new OpMode). */
    public void clear() {
        lockN = 0;
        initN = 0;
        initSeq = -1;
        initDone = false;
        camResid = 0.0;
        camResidInit = false;
        goalHive = -1;
        goalCell = -1;
        for (int h = 0; h < 2; h++) {
            creepX[h] = 0.0;
            creepY[h] = 0.0;
            creepNs[h] = 0L;
            creepTips[h] = 0L;
        }
        singleCellHive = -1;
    }

    /** The armed shot's target CELL (NOT_GOAL_TAG [B]); -1, -1 when no shot is armed. */
    public void setGoal(int hive, int cell) {
        goalHive = hive;
        goalCell = cell;
    }

    /** The goal CELL as last set ({@link #setGoal}; tests and telemetry): its HIVE, -1 when no shot is armed. */
    public int goalHive() {
        return goalHive;
    }

    /** The goal CELL as last set: its cell index, -1 when no shot is armed. */
    public int goalCell() {
        return goalCell;
    }

    /** The FULL-mode heading residual, low-passed (rad; the turret zero check, 8.9). */
    public double camYawResidRad() {
        return camResid;
    }

    /** Tags dropped by NOT_GOAL_TAG. */
    public long notGoalDrops() {
        return dropNotGoal;
    }

    /** The solver (for the operation-count test). */
    public TagSolver solver() {
        return solver;
    }

    /**
     * One loop, step 5g.
     *
     * @param est the pinned estimator, already fed this loop's odometry (5f); null skips the estimator (tests)
     */
    public void process(LocFrame in, Vision vision, OdomHistory oh, MechanismHistory mh, RangeLayer rl,
                        PoseUncertainty u, KineticPoseEstimator est, Context ctx, Out out, UpdateRecord rec) {
        out.clear();
        rec.clear();
        rec.source = UpdateRecord.SOURCE_TAG;
        singleCellHive = -1;
        LimelightInputs ll = in.limelight;
        if (ll == null) {
            return;
        }
        vision.update(ll);
        out.tried = ll.connected && (vision.newFrame() || vision.duplicate());
        RejectReason r = gate(in, vision, oh, mh, rl, u, est, ctx, out, rec);
        out.reason = r;
        if (r != RejectReason.NONE && r != RejectReason.HEADING_JUMP) {
            rec.reject(r);
        }
    }

    private RejectReason gate(LocFrame in, Vision vision, OdomHistory oh, MechanismHistory mh, RangeLayer rl,
                              PoseUncertainty u, KineticPoseEstimator est, Context ctx, Out out, UpdateRecord rec) {
        LimelightInputs ll = in.limelight;
        if (!p.enabled) {
            return RejectReason.TAGS_DISABLED;
        }
        if (!ll.connected) {
            return RejectReason.LL_DISCONNECTED;
        }
        if (ll.pipeline != p.aprilTagPipeline) {
            return RejectReason.WRONG_PIPELINE;
        }
        if (!ll.valid || ll.tagCount <= 0) {
            return RejectReason.NO_TAGS;
        }
        if (vision.duplicate() || !vision.newFrame()) {
            return RejectReason.DUPLICATE;
        }
        out.tried = true;
        long tCap = vision.captureNs();
        out.captureNs = tCap;
        rec.captureNs = tCap;
        rec.captureAltNs = vision.captureAltNs();
        long ageNs = ll.readNs - tCap;
        if (ageNs < 0 || ageNs * 1e-9 > p.maxAgeS || tCap < oh.oldestNs() || !oh.sample(tCap, odo3)) {
            return RejectReason.STALE;
        }
        if (!in.cameraPoseKnown() || !mh.sample(tCap, mech) || !mech.turretValid || !mech.liftValid) {
            return RejectReason.CAMERA_POSE_UNKNOWN;
        }
        LocSignals sig = in.signals;
        if (sig != null && (sig.tiltState == TiltState.TILT_UNKNOWN || sig.tiltRad > p.tiltMaxRad)) {
            return RejectReason.ROBOT_TILTED;
        }
        if (!rl.seeded() && !ctx.lost) {
            return RejectReason.CAMERA_POSE_UNKNOWN;
        }
        // the predicted best pose at capture: T o odo(t_cap) plus the estimator's offset
        rl.toField(odo3[0], odo3[1], odo3[2], pred3);
        double prX = pred3[0] + ctx.estOffXM;
        double prY = pred3[1] + ctx.estOffYM;
        double prH = Angles.normalize(pred3[2] + ctx.estOffHRad);
        if (ctx.lost && ll.botposeTagCount > 0 && finiteBotpose(ll)) {
            // first lock from LOST: the Limelight's own fix (FTC field frame, m and deg [VERIFY]) is the solve's guess,
            // because 3 Gauss-Newton steps need a start near the truth; the solve itself still uses only tx and ty
            FieldFrames.ftcToF(ll.botpose[0], ll.botpose[1], StrictMath.toRadians(ll.botpose[5]), guess3);
            prX = guess3[0];
            prY = guess3[1];
            prH = guess3[2];
        }
        // --- per-tag gates: UNKNOWN_TAG, HIVE_STATE_UNKNOWN, TAG_ON_MOVING_CELL, NOT_GOAL_TAG
        int n = Math.min(ll.tagCount, MAX_TAGS_IN_FRAME);
        int left = 0;
        for (int i = 0; i < n; i++) {
            dropped[i] = !TagMap.valid(ll.tagId[i]);
            if (!dropped[i]) {
                left++;
            }
        }
        if (left == 0) {
            return RejectReason.UNKNOWN_TAG;
        }
        HiveModel hives = in.hives;
        double[] pc = u.matrix();
        boolean singleCellOk = !ctx.lost
                && Math.sqrt(Math.max(pc[0], pc[4])) <= p.hiveSingleCellMaxSigmaM;
        Alliance alliance = in.match != null ? in.match.alliance : Alliance.RED;
        RejectReason hiveReason = RejectReason.NONE;
        for (int hive = TagMap.HIVE_RED; hive <= TagMap.HIVE_BLUE; hive++) {
            int count = 0;
            for (int i = 0; i < n; i++) {
                if (!dropped[i] && TagMap.hiveOf(ll.tagId[i]) == hive) {
                    count++;
                }
            }
            if (count == 0) {
                continue;
            }
            // report first: a fit that disagrees with a CONFIRMED state (or fits neither) opens the mid-tip window
            int believed = hives != null && hives.confident(hive)
                    ? (hives.audUp(hive) ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP) : -1;
            int fit = fitState(ll, hive, n, prX, prY, prH, mech.turretRad, mech.liftM, singleCellOk, believed);
            if (hives != null && fit >= 0) {
                hives.reportFit(hive, fit, tCap);
            }
            RejectReason why = RejectReason.NONE;
            boolean opponent = (hive == TagMap.HIVE_RED) != (alliance == Alliance.RED);
            boolean oneCell = fitCells(ll, hive, n) != 3;
            creepStep(hive, oneCell, hives, tCap);
            if (hives == null || !hives.confident(hive)) {
                why = RejectReason.HIVE_STATE_UNKNOWN;
            } else if (hives.midTip(hive, tCap) || fit == HiveModel.FIT_NEITHER) {
                why = RejectReason.TAG_ON_MOVING_CELL;
            } else if (opponent && !p.useOpponentHiveTags) {
                why = RejectReason.HIVE_STATE_UNKNOWN;
            }
            if (why != RejectReason.NONE) {
                for (int i = 0; i < n; i++) {
                    if (!dropped[i] && TagMap.hiveOf(ll.tagId[i]) == hive) {
                        dropped[i] = true;
                        left--;
                    }
                }
                if (hiveReason == RejectReason.NONE || why.code < hiveReason.code) {
                    hiveReason = why;
                }
            }
        }
        if (left == 0) {
            return hiveReason;
        }
        singleCellHive = keptSingleCellHive(ll, n);
        singleCellModel = hives;
        singleCellNs = tCap;
        if (p.preferGoalTags && goalHive >= 0) {
            int goalTags = 0;
            for (int i = 0; i < n; i++) {
                if (!dropped[i] && TagMap.hiveOf(ll.tagId[i]) == goalHive && TagMap.cellOf(ll.tagId[i]) == goalCell) {
                    goalTags++;
                }
            }
            if (goalTags >= 2) {
                for (int i = 0; i < n; i++) {
                    if (!dropped[i] && !(TagMap.hiveOf(ll.tagId[i]) == goalHive
                            && TagMap.cellOf(ll.tagId[i]) == goalCell)) {
                        dropped[i] = true;
                        left--;
                        dropNotGoal++;
                    }
                }
            }
        }
        // --- rate gates over the exposure-plus-latency window (L4)
        long from = tCap - (long) (p.exposureS * 1e9);
        long to = ll.readNs;
        double camRate = maxCamYawRate(oh, mh, from, to);
        if (camRate > p.maxCamYawRateRadPerS) {
            return RejectReason.TURNING_TOO_FAST;
        }
        long rev = mh.lastReversalNs();
        if (mh.maxTurretRateRadPerS(from, to) > p.maxTurretRateRadPerS
                || (rev != Long.MIN_VALUE && (to - rev) * 1e-9 < p.reversalHoldS && rev <= to)) {
            return RejectReason.TURRET_MOVING_TOO_FAST;
        }
        double speed = oh.speedAtMps(tCap);
        if (speed > p.maxSpeedMps) {
            return RejectReason.MOVING_TOO_FAST;
        }
        // --- the 8 largest remaining tags, their map points (believed states), size, and range
        int kept = 0;
        for (int i = 0; i < n; i++) {
            if (!dropped[i]) {
                keep[kept++] = i;
            }
        }
        for (int a = 1; a < kept; a++) {
            int v = keep[a];
            int b = a - 1;
            while (b >= 0 && ll.taPct[keep[b]] < ll.taPct[v]) {
                keep[b + 1] = keep[b];
                b--;
            }
            keep[b + 1] = v;
        }
        if (kept > TagSolver.MAX_TAGS) {
            kept = TagSolver.MAX_TAGS;
        }
        obs.clear();
        chain.cameraInField(prX, prY, prH, mech.turretRad, mech.liftM, 0.0, cam);
        boolean anyNear = false;
        int mask = 0;
        double area = 0.0;
        for (int k = 0; k < kept; k++) {
            int i = keep[k];
            int id = ll.tagId[i];
            boolean audUp = hives != null && hives.audUp(TagMap.hiveOf(id));
            TagMap.center(id, audUp, pt3);
            double dx = pt3[0] - cam.xM;
            double dy = pt3[1] - cam.yM;
            double dz = pt3[2] - cam.zM;
            double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double size = Vision.tagSizePx(ll, i);
            if (Double.isNaN(size)) {
                size = 54.0 / Math.max(range, 1e-3); // about 54 px at 1 m (8.2) [est]
            }
            if (range > p.maxRangeM || size < p.minTagPx) {
                continue; // TOO_FAR per tag: the frame goes on with the others (refused only when none is left)
            }
            anyNear = true;
            obs.add(id, Vision.txRad(ll, i), Vision.tyRad(ll, i), pt3[0], pt3[1],
                    pt3[2], size);
            mask |= TagMap.bit(id);
            area = Math.max(area, ll.taPct[i]);
        }
        out.tagMask = mask;
        out.tagCount = obs.count;
        rec.tagMask = mask;
        rec.tagCount = obs.count;
        if (!anyNear) {
            return RejectReason.TOO_FAR;
        }
        // --- the solve
        TagSolver.Mode mode = TagSolver.chooseMode(obs, p.fullBaselineM, p.minTagPx);
        double[] pm = u.matrix();
        double sThetaPred = Math.sqrt(pm[8] + p.headFloorRad * p.headFloorRad);
        noise.sigmaAngRad = p.sigmaAngRad;
        noise.sigmaMapM = p.sigmaMapM;
        noise.sigmaTimeS = p.sigmaTimeS;
        noise.exposureS = p.exposureS;
        noise.sigmaPitchRad = p.sigmaPitchRad + p.pitchPerGRad * Math.abs(ctx.accelMps2) / G;
        double omega = oh.turnRateAtRadPerS(tCap);
        noise.omegaCamRadPerS = (Double.isNaN(omega) ? 0.0 : omega) + mh.turretRateRadPerS();
        noise.fullMaxHeadSigmaRad = p.fullMaxHeadSigmaRad;
        out.solves = 1;
        out.tagsSolved = obs.count;
        boolean ok = solver.solve(obs, mech.turretRad, mech.liftM, prX, prY, prH, mode, sThetaPred, noise, res);
        out.iterations = solver.lastIterations();
        mode = res.mode; // an ill-conditioned FULL comes back as XY (8.5)
        out.mode = mode;
        rec.mode = mode == TagSolver.Mode.FULL ? UpdateRecord.MODE_FULL : UpdateRecord.MODE_XY;
        rec.dPitchRad = res.dPitchRad;
        if (!ok || !(res.rmsRad <= p.maxResidRad)) {
            return RejectReason.RESIDUAL_TOO_BIG;
        }
        if (Math.abs(res.dPitchRad) > p.pitchSolveOffK * noise.sigmaPitchRad) {
            return RejectReason.PITCH_SOLVE_OFF;
        }
        if (outOfBounds(res.xM, res.yM, res.hRad)) {
            return RejectReason.OUT_OF_BOUNDS;
        }
        double sx = Math.sqrt(Math.max(0.0, res.cov9[0]));
        double sy = Math.sqrt(Math.max(0.0, res.cov9[4]));
        double vTerm = Double.isNaN(speed) ? 0.0 : speed * p.sigmaTimeS;
        sx = Math.max(Math.sqrt(sx * sx + vTerm * vTerm), p.posFloorM);
        sy = Math.max(Math.sqrt(sy * sy + vTerm * vTerm), p.posFloorM);
        double sh;
        double solvedH = res.hRad;
        boolean demoted = false;
        if (mode == TagSolver.Mode.FULL) {
            double hRes = Angles.normalize(res.hRad - prH);
            boolean auto = in.match != null && in.match.opModeKind == MatchInputs.Kind.AUTO;
            double limit = auto ? p.headingJumpAutoRad : p.headingJumpTeleopRad;
            if (p.headingJumpEnabled && ctx.running && Math.abs(hRes) > limit) {
                demoted = true; // 8.6 HEADING_JUMP: position kept, heading held
                solvedH = prH;
                sh = p.xyHeadingStdRad;
            } else {
                double half = 0.5 * p.backlashRad;
                sh = Math.max(Math.sqrt(Math.max(0.0, res.cov9[8]) + half * half), p.headFloorRad);
                if (!camResidInit) {
                    camResid = hRes;
                    camResidInit = true;
                } else {
                    double dt = in.ctx != null ? in.ctx.dtCappedS : 0.02;
                    camResid += (hRes - camResid) * Math.min(1.0, dt / p.camResidTauS);
                }
            }
        } else {
            sh = p.xyHeadingStdRad;
            solvedH = prH;
        }
        out.demoted = demoted;
        out.xM = res.xM;
        out.yM = res.yM;
        out.hRad = solvedH;
        out.predHRad = prH;
        out.sxM = sx;
        out.syM = sy;
        out.sHRad = sh;
        rec.z = res.xM;
        rec.z2 = res.yM;
        rec.nu = res.xM - prX;
        rec.nu2 = res.yM - prY;
        rec.rX = sx * sx;
        rec.rY = sy * sy;
        rec.rH = sh * sh;
        rec.dof = mode == TagSolver.Mode.FULL && !demoted ? 3 : 2;
        // --- the consistency number (logged; refuses only with TAG_D2_GATE_ENABLED).
        // KINETIC-GAP G34: remove this gate and the heading gate when a Kinetic pin gates addVision statistically.
        boolean full = mode == TagSolver.Mode.FULL && !demoted;
        out.d2 = d2(pm, sx, sy, sh, res.xM - prX, res.yM - prY, Angles.normalize(solvedH - prH), full);
        rec.d2 = out.d2;
        if (p.d2GateEnabled && !(out.d2 <= (full ? CHI2_3 : CHI2_2))) {
            return RejectReason.TAG_INCONSISTENT;
        }
        // implied pose now: the solved pose carried forward by the odometry since capture
        double nowX = rl.odoX();
        double nowY = rl.odoY();
        double nowH = rl.odoH();
        double offH = Angles.normalize(solvedH - odo3[2]);
        double c = StrictMath.cos(offH);
        double s = StrictMath.sin(offH);
        double offX = res.xM - (c * odo3[0] - s * odo3[1]);
        double offY = res.yM - (s * odo3[0] + c * odo3[1]);
        double impX = offX + c * nowX - s * nowY;
        double impY = offY + s * nowX + c * nowY;
        double impH = Angles.normalize(nowH + offH);
        boolean inInit = in.inInit();
        if (ctx.lost) {
            return firstLock(full, tCap, impX, impY, impH, sx, sy, sh, u, est, out, rec);
        }
        if (inInit) {
            return initRefine(full, ctx, prX, prY, tCap, sx, sy, sh, u, est, out, rec);
        }
        RejectReason estReason = send(est, res.xM, res.yM, solvedH, tCap, obs.count, res.avgRangeM, area, sx, sy, sh,
                full, u, out, rec);
        if (estReason != RejectReason.NONE) {
            return estReason;
        }
        return demoted ? RejectReason.HEADING_JUMP : RejectReason.NONE;
    }

    private RejectReason send(KineticPoseEstimator est, double x, double y, double h, long tCap, int tags,
                              double avgRangeM, double area, double sx, double sy, double sh, boolean full,
                              PoseUncertainty u, Out out, UpdateRecord rec) {
        if (est == null) {
            return RejectReason.NONE;
        }
        for (int k = 0; k < obs.count; k++) {
            estIds[k] = obs.id[k];
        }
        est.visionTags(estIds, obs.count);
        int d = est.addVision(QbLocalizer.ftcX(x, y), QbLocalizer.ftcY(x, y), QbLocalizer.ftcHeading(h), tCap, tags,
                avgRangeM / QbLocalizer.INCH_M, area, sy / QbLocalizer.INCH_M, sx / QbLocalizer.INCH_M, sh);
        out.sent = true;
        out.estDecision = d;
        rec.estDecision = d;
        if (d == KineticPoseEstimator.ACCEPTED) {
            out.accepted = true;
            rec.accepted = true;
            u.tagAccepted(sx * sx, sy * sy, full ? sh * sh : Double.POSITIVE_INFINITY);
            rec.pXAfter = u.matrix()[0];
            rec.pYAfter = u.matrix()[4];
            rec.pHAfter = u.matrix()[8];
            return RejectReason.NONE;
        }
        RejectReason r = RejectReason.fromEstimator(d);
        return r == null ? RejectReason.EST_DISABLED : r;
    }

    private RejectReason firstLock(boolean full, long tCap, double x, double y, double h, double sx, double sy,
                                   double sh, PoseUncertainty u, KineticPoseEstimator est, Out out,
                                   UpdateRecord rec) {
        if (!full) {
            lockN = 0;
            return RejectReason.NONE;
        }
        // drop frames older than the window
        int w = 0;
        for (int i = 0; i < lockN; i++) {
            if ((tCap - lockT[i]) * 1e-9 <= p.firstLockWindowS) {
                lockT[w] = lockT[i];
                lockX[w] = lockX[i];
                lockY[w] = lockY[i];
                lockH[w] = lockH[i];
                w++;
            }
        }
        lockN = w;
        if (lockN == lockT.length) {
            for (int i = 1; i < lockN; i++) {
                lockT[i - 1] = lockT[i];
                lockX[i - 1] = lockX[i];
                lockY[i - 1] = lockY[i];
                lockH[i - 1] = lockH[i];
            }
            lockN--;
        }
        lockT[lockN] = tCap;
        lockX[lockN] = x;
        lockY[lockN] = y;
        lockH[lockN] = h;
        lockN++;
        int need = Math.max(1, p.firstLockFrames);
        if (lockN < need) {
            return RejectReason.NONE;
        }
        for (int i = lockN - need; i < lockN; i++) {
            for (int j = i + 1; j < lockN; j++) {
                double dx = lockX[i] - lockX[j];
                double dy = lockY[i] - lockY[j];
                if (Math.sqrt(dx * dx + dy * dy) > p.firstLockAgreeM
                        || Angles.distance(lockH[i], lockH[j]) > p.firstLockAgreeRad) {
                    return RejectReason.NONE;
                }
            }
        }
        out.firstLock = true;
        out.lockXM = x;
        out.lockYM = y;
        out.lockHRad = h;
        u.resetDiagonal(sx, sy, sh);
        if (est != null) {
            est.reset(QbLocalizer.ftcX(x, y), QbLocalizer.ftcY(x, y), QbLocalizer.ftcHeading(h));
        }
        lockN = 0;
        rec.accepted = true;
        return RejectReason.NONE;
    }

    private RejectReason initRefine(boolean full, Context ctx, double prX, double prY, long tCap, double sx,
                                    double sy, double sh, PoseUncertainty u, KineticPoseEstimator est, Out out,
                                    UpdateRecord rec) {
        if (ctx.seedSeq != initSeq) {
            initSeq = ctx.seedSeq;
            initN = 0;
            initDone = false;
        }
        if (initDone || !full || !ctx.seeded) {
            return RejectReason.NONE;
        }
        double dx = res.xM - prX;
        double dy = res.yM - prY;
        if (Math.sqrt(dx * dx + dy * dy) > p.initSeedM) {
            initN = 0;
            return RejectReason.NONE;
        }
        if (initN == initX.length) {
            for (int i = 1; i < initN; i++) {
                initX[i - 1] = initX[i];
                initY[i - 1] = initY[i];
                initH[i - 1] = initH[i];
            }
            initN--;
        }
        initX[initN] = res.xM;
        initY[initN] = res.yM;
        initH[initN] = res.hRad;
        initN++;
        int need = Math.max(1, p.initFrames);
        if (initN < need) {
            return RejectReason.NONE;
        }
        double mx = 0;
        double my = 0;
        double mh = 0;
        int first = initN - need;
        for (int i = first; i < initN; i++) {
            for (int j = i + 1; j < initN; j++) {
                double ex = initX[i] - initX[j];
                double ey = initY[i] - initY[j];
                if (Math.sqrt(ex * ex + ey * ey) > p.initAgreeM
                        || Angles.distance(initH[i], initH[j]) > p.initAgreeRad) {
                    return RejectReason.NONE;
                }
            }
            mx += initX[i];
            my += initY[i];
            mh += Angles.normalize(initH[i] - initH[first]);
        }
        mx /= need;
        my /= need;
        mh = Angles.normalize(initH[first] + mh / need);
        initDone = true;
        out.initRefined = true;
        // one frame's std devs: frames from a still robot are not independent (8.10)
        return send(est, mx, my, mh, tCap, obs.count, res.avgRangeM, 0.0, sx, sy, sh, true, u, out, rec);
    }

    private double d2(double[] pm, double sx, double sy, double sh, double nx, double ny, double nh, boolean full) {
        if (full) {
            for (int i = 0; i < 9; i++) {
                s9[i] = pm[i];
            }
            s9[0] += sx * sx;
            s9[4] += sy * sy;
            s9[8] += sh * sh;
            if (!k3.invertSpd(s9, 3, sInv9)) {
                return Double.NaN;
            }
            nu3[0] = nx;
            nu3[1] = ny;
            nu3[2] = nh;
            double d = 0;
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    d += nu3[i] * sInv9[3 * i + j] * nu3[j];
                }
            }
            return d;
        }
        double a = pm[0] + sx * sx;
        double b = 0.5 * (pm[1] + pm[3]);
        double dd = pm[4] + sy * sy;
        double det = a * dd - b * b;
        if (!(det > 0)) {
            return Double.NaN;
        }
        return (nx * (dd * nx - b * ny) + ny * (a * ny - b * nx)) / det;
    }

    private static boolean finiteBotpose(LimelightInputs ll) {
        double a = ll.botpose[0] + ll.botpose[1] + ll.botpose[5];
        return !Double.isNaN(a) && !Double.isInfinite(a);
    }

    /**
     * 8.6 OUT_OF_BOUNDS: the robot footprint more than the margin outside the field, or the robot center inside the HIVE
     * frame footprint ({@code hive.frameWidth} by {@code hive.frameDepth}, Competition Manual TU13 9.6, centered on the
     * field: no robot can stand there).
     */
    boolean outOfBounds(double x, double y, double h) {
        double size = FieldConfig.FIELD_SIZE_M;
        if (Math.abs(x - size / 2.0) < FieldConfig.HIVE_FRAME_WIDTH_M / 2.0
                && Math.abs(y - size / 2.0) < FieldConfig.HIVE_FRAME_DEPTH_M / 2.0) {
            return true;
        }
        double c = StrictMath.cos(h);
        double s = StrictMath.sin(h);
        for (int k = 0; k < 4; k++) {
            double ax = (k & 1) == 0 ? QbConfig.Size.EXTENT_FRONT_M : -QbConfig.Size.EXTENT_REAR_M;
            double ay = (k & 2) == 0 ? QbConfig.Size.EXTENT_LEFT_M : -QbConfig.Size.EXTENT_RIGHT_M;
            double cx = x + c * ax - s * ay;
            double cy = y + s * ax + c * ay;
            if (cx < -p.boundsMarginM || cy < -p.boundsMarginM || cx > size + p.boundsMarginM
                    || cy > size + p.boundsMarginM) {
                return true;
            }
        }
        return false;
    }

    /**
     * The camera's largest yaw rate in the field over [from, to]: per odometry segment, the robot turn plus the turret
     * turn over the same span (8.6 TURNING_TOO_FAST, L4).
     */
    static double maxCamYawRate(OdomHistory oh, MechanismHistory mh, long from, long to) {
        double best = 0.0;
        int n = oh.size();
        for (int k = 0; k + 1 < n; k++) {
            long ti = oh.timeAt(k);
            long tj = oh.timeAt(k + 1);
            if (ti < from) {
                break;
            }
            if (tj > to) {
                continue;
            }
            double dh = oh.unwrappedHeadingRad(ti) - oh.unwrappedHeadingRad(tj);
            double a = mh.turretAtRad(ti);
            double b = mh.turretAtRad(tj);
            double dpsi = Double.isNaN(a) || Double.isNaN(b) ? 0.0 : a - b;
            double rate = Math.abs(dh + dpsi) / ((ti - tj) * 1e-9);
            if (rate > best) {
                best = rate;
            }
        }
        return best;
    }

    /**
     * The 8.7 tilt-state fit of one HIVE's tags: {@code HiveModel.FIT_*}, or -1 when undecided (states too close).
     *
     * <p>Each state is tried on its own: the lens is first placed in x and y from the tags' horizontal angles (their
     * map points in that state, 2 damped Gauss-Newton steps), then the vertical residuals are taken. With both CELLs in view the
     * score is the difference of the two CELLs' mean residuals, so a common pitch or range error cancels and only the
     * tilt (one CELL up, the other down) remains; with one CELL in view it is that CELL's mean residual, used only when
     * {@code singleCellOk} (the position is known well).
     */
    int fitState(LimelightInputs ll, int hive, int n, double x, double y, double h, double turretRad, double liftM,
                 boolean singleCellOk, int believed) {
        if (!singleCellOk && fitCells(ll, hive, n) != 3) {
            return -1;
        }
        // the lens placement needs two tags of one CELL a sticker apart (a horizontal baseline in either state)
        boolean place = false;
        for (int i = 0; i < n && !place; i++) {
            if (dropped[i] || TagMap.hiveOf(ll.tagId[i]) != hive) {
                continue;
            }
            for (int j = i + 1; j < n; j++) {
                if (!dropped[j] && TagMap.hiveOf(ll.tagId[j]) == hive
                        && TagMap.cellOf(ll.tagId[i]) == TagMap.cellOf(ll.tagId[j])
                        && TagMap.indexOnSticker(ll.tagId[i]) != TagMap.indexOnSticker(ll.tagId[j])) {
                    place = true;
                    break;
                }
            }
        }
        // a CONFIRMED state is tried first: when it fits, the other state cannot (the limit is under half the gap)
        if (believed == HiveModel.FIT_AUD_UP || believed == HiveModel.FIT_REAR_UP) {
            boolean up = believed == HiveModel.FIT_AUD_UP;
            double sb = fitScore(ll, hive, n, x, y, h, turretRad, liftM, place, up);
            if (!Double.isNaN(sb) && fitGap >= StrictMath.toRadians(1.0) && sb < p.hiveFitShare * fitGap
                    && p.hiveFitShare < 0.5) {
                return believed;
            }
        }
        double scoreUp = fitScore(ll, hive, n, x, y, h, turretRad, liftM, place, true);
        double gap = fitGap;
        double scoreRear = fitScore(ll, hive, n, x, y, h, turretRad, liftM, place, false);
        if (Double.isNaN(scoreUp) || Double.isNaN(scoreRear)) {
            return -1;
        }
        if (gap < StrictMath.toRadians(1.0)) {
            return -1;
        }
        double fitLimit = p.hiveFitShare * gap;
        boolean upFits = scoreUp < fitLimit;
        boolean rearFits = scoreRear < fitLimit;
        if (upFits && !rearFits) {
            return HiveModel.FIT_AUD_UP;
        }
        if (rearFits && !upFits) {
            return HiveModel.FIT_REAR_UP;
        }
        if (!upFits && !rearFits) {
            return HiveModel.FIT_NEITHER;
        }
        return -1;
    }

    /** The gap (rad) between the two states' predictions, left by the last {@link #fitScore} call. */
    private double fitGap;

    /*
     * Single-CELL creep guard. A CELL that starts to swing moves its tags a few mm per frame; with only that CELL in view
     * the fit is made against a pose the same tags keep pulling along, so it never fails (HIVE_TIP sim, M3 integration).
     * The net correction such frames make is summed per HIVE with a leak; over the limit, the HIVE is reported as fitting
     * neither state, which opens HiveModel's mid-tip window (its tags are TAG_ON_MOVING_CELL for the window), and the
     * sum restarts. Both CELLs in view (the fit is then strong) or a new tip count clear the sum.
     */
    private final double[] creepX = new double[2];
    private final double[] creepY = new double[2];
    private final long[] creepNs = new long[2];
    private final long[] creepTips = new long[2];
    private final long[] creepTrips = new long[2];
    /** The HIVE whose single CELL fed the frame sent this loop (-1: none or more than one CELL), its model and time. */
    private int singleCellHive = -1;
    private HiveModel singleCellModel;
    private long singleCellNs;

    /**
     * Adds this loop's applied correction (frame F, m) of an accepted tag frame to the creep sum of the HIVE whose single
     * CELL fed it; called by the localizer after the fold.
     */
    public void noteCorrection(double cdx, double cdy) {
        int h = singleCellHive;
        if (h < 0) {
            return;
        }
        singleCellHive = -1;
        creepX[h] += cdx;
        creepY[h] += cdy;
        if (Math.sqrt(creepX[h] * creepX[h] + creepY[h] * creepY[h]) > p.creepLimitM) {
            creepX[h] = 0.0;
            creepY[h] = 0.0;
            creepTrips[h]++;
            if (singleCellModel != null) {
                singleCellModel.reportFit(h, HiveModel.FIT_NEITHER, singleCellNs);
            }
        }
    }

    /** Times the creep guard opened {@code hive}'s mid-tip window (log and tests). */
    public long creepTrips(int hive) {
        return hive >= 0 && hive < 2 ? creepTrips[hive] : 0L;
    }

    /** Leaks {@code hive}'s creep sum to {@code tNs}; clears it on both CELLs in view or a new tip count. */
    private void creepStep(int hive, boolean oneCell, HiveModel hives, long tNs) {
        long tips = hives != null ? hives.tips(hive) : 0L;
        if (!oneCell || tips != creepTips[hive]) {
            creepX[hive] = 0.0;
            creepY[hive] = 0.0;
            creepTips[hive] = tips;
        } else if (creepNs[hive] != 0L && tNs > creepNs[hive]) {
            double k = StrictMath.exp(-(tNs - creepNs[hive]) * 1e-9 / Math.max(p.creepTauS, 1e-3));
            creepX[hive] *= k;
            creepY[hive] *= k;
        }
        creepNs[hive] = tNs;
    }

    /** The HIVE whose one CELL holds every kept tag, or -1 (no tag, two CELLs, or both HIVEs). */
    private int keptSingleCellHive(LimelightInputs ll, int n) {
        int hive = -1;
        int cell = -1;
        for (int i = 0; i < n; i++) {
            if (dropped[i]) {
                continue;
            }
            int h = TagMap.hiveOf(ll.tagId[i]);
            int c = TagMap.cellOf(ll.tagId[i]);
            if (hive < 0) {
                hive = h;
                cell = c;
            } else if (h != hive || c != cell) {
                return -1;
            }
        }
        return hive;
    }


    /** One state's fit score (rad; NaN when no tag can be predicted); leaves the state gap in {@link #fitGap}. */
    private double fitScore(LimelightInputs ll, int hive, int n, double x, double y, double h, double turretRad,
                            double liftM, boolean place, boolean audUp) {
        boolean bothCells = fitCells(ll, hive, n) == 3;
        chain.cameraInField(x, y, h, turretRad, liftM, 0.0, cam);
        if (place) {
            // place the lens in x and y from the tags' horizontal angles in this state (heading held), so a position
            // error does not read as a height
            fitPlaceLens(ll, hive, n, audUp);
        }
        double sumAud = 0;
        double sumRear = 0;
        double gapAud = 0;
        double gapRear = 0;
        int nAud = 0;
        int nRear = 0;
        for (int i = 0; i < n; i++) {
            if (dropped[i] || TagMap.hiveOf(ll.tagId[i]) != hive) {
                continue;
            }
            int id = ll.tagId[i];
            TagMap.center(id, audUp, pt3);
            CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
            double tThis = ang2[1];
            TagMap.center(id, !audUp, pt3);
            CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
            double tOther = ang2[1];
            if (Double.isNaN(tThis) || Double.isNaN(tOther)) {
                continue;
            }
            double r = Vision.tyRad(ll, i) - tThis;
            if (TagMap.cellOf(id) == TagMap.CELL_AUDIENCE) {
                sumAud += r;
                gapAud += tThis - tOther;
                nAud++;
            } else {
                sumRear += r;
                gapRear += tThis - tOther;
                nRear++;
            }
        }
        if (nAud == 0 && nRear == 0) {
            fitGap = 0.0;
            return Double.NaN;
        }
        if (nAud > 0 && nRear > 0) {
            fitGap = Math.abs(gapAud / nAud - gapRear / nRear);
            return Math.abs(sumAud / nAud - sumRear / nRear);
        }
        int m = nAud + nRear;
        fitGap = Math.abs((gapAud + gapRear) / m);
        return Math.abs((sumAud + sumRear) / m);
    }

    /** Which CELLs of {@code hive} are in the kept tags: bit 1 audience, bit 2 rear. */
    private int fitCells(LimelightInputs ll, int hive, int n) {
        int cells = 0;
        for (int i = 0; i < n; i++) {
            if (!dropped[i] && TagMap.hiveOf(ll.tagId[i]) == hive) {
                cells |= TagMap.cellOf(ll.tagId[i]) == TagMap.CELL_AUDIENCE ? 1 : 2;
            }
        }
        return cells;
    }

    /**
     * Moves {@code cam} in x and y so the hive's tags' predicted horizontal angles match the measured ones (2 damped
     * Gauss-Newton steps over at most 2 tags per CELL, the CPU budget's share).
     */
    private void fitPlaceLens(LimelightInputs ll, int hive, int n, boolean audUp) {
        final double e = 1e-3;
        for (int it = 0; it < 2; it++) {
            double a11 = 0;
            double a12 = 0;
            double a22 = 0;
            double b1 = 0;
            double b2 = 0;
            int usedAud = 0;
            int usedRear = 0;
            for (int i = 0; i < n; i++) {
                if (dropped[i] || TagMap.hiveOf(ll.tagId[i]) != hive) {
                    continue;
                }
                boolean aud = TagMap.cellOf(ll.tagId[i]) == TagMap.CELL_AUDIENCE;
                if ((aud ? usedAud : usedRear) >= 2) {
                    continue;
                }
                TagMap.center(ll.tagId[i], audUp, pt3);
                CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
                double t0 = ang2[0];
                cam.xM += e;
                CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
                double tx = ang2[0];
                cam.xM -= e;
                cam.yM += e;
                CameraChain.predictAngles(cam, pt3[0], pt3[1], pt3[2], ang2);
                double ty = ang2[0];
                cam.yM -= e;
                if (Double.isNaN(t0) || Double.isNaN(tx) || Double.isNaN(ty)) {
                    continue;
                }
                if (aud) {
                    usedAud++;
                } else {
                    usedRear++;
                }
                double jx = (tx - t0) / e;
                double jy = (ty - t0) / e;
                double r = Vision.txRad(ll, i) - t0;
                a11 += jx * jx;
                a12 += jx * jy;
                a22 += jy * jy;
                b1 += jx * r;
                b2 += jy * r;
            }
            double damp = 1e-3 * (a11 + a22); // Levenberg damping: the row seen end-on is nearly singular
            a11 += damp;
            a22 += damp;
            double det = a11 * a22 - a12 * a12;
            if (!(det > 0)) {
                return;
            }
            double dx = (a22 * b1 - a12 * b2) / det;
            double dy = (a11 * b2 - a12 * b1) / det;
            double step = Math.sqrt(dx * dx + dy * dy);
            if (!(step <= 0.5)) {
                if (!(step < Double.POSITIVE_INFINITY)) {
                    return;
                }
                dx *= 0.5 / step;
                dy *= 0.5 / step;
            }
            cam.xM += dx;
            cam.yM += dy;
        }
    }
}
