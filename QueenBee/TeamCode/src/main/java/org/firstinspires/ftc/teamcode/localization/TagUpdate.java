package org.firstinspires.ftc.teamcode.localization;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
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
 * The tag update: the newest Limelight frame through the gates in order, the HIVE tilt-state fit ({@link HiveTagFit}), the
 * tag solve ({@link TagSolver}), and then one of: the pinned estimator (at most one {@code addVision} per loop), the INIT
 * seed refinement, or the first lock while LOST. Field frame F, SI; the estimator takes FTC-frame inches.
 */
public final class TagUpdate {
    /** A hand zero this far from what the tags show is wrong (TurretRehome.tagResidualRad). */
    private static final double HAND_ZERO_OFF_RAD = 0.105;
    private static final double HAND_ZERO_WILD_RAD = 0.52; // no pose error a good zero meets makes this [est]
    private static final double WITNESS_BEARING_RAD = StrictMath.toRadians(40.0);
    private double witnessErr = Double.NaN;
    private double witnessBearing;
    private double handBearingRad;
    // the middle three quarters of the Limelight 3A's 54.5 x 42 deg picture, near and face on enough to read
    private static final double IN_PICTURE_TAN_X = 0.75 * StrictMath.tan(StrictMath.toRadians(27.25));
    private static final double IN_PICTURE_TAN_Y = 0.75 * StrictMath.tan(StrictMath.toRadians(21.0));
    private static final double IN_PICTURE_M = 2.5;
    private static final double IN_PICTURE_FACE_COS = 0.5;
    private final double[] face3 = new double[3];
    private static final double HAND_SIGMAS = 3.0;
    private static final double HAND_ELEVATION_RAD = 0.07;
    private int handTags;
    private double handRangeM;
    private static final long VIEW_FRESH_NS = 300_000_000L;
    private long viewKey;
    private long viewNs;
    /** The tag limits (SI). */
    public static final class Params {
        public boolean enabled = true;
        /** The Limelight's AprilTag pipeline index. */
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
        /** A FULL solve with a heading sigma above this is used as XY. */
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
        /** Off-heading FULL fixes are used as XY: a turret that lost its zero must not turn the pose. */
        public boolean headingJumpEnabled = true;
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
        /** INIT refinement: frames, agreement, and distance from the seed. */
        public int initFrames = 5;
        public double initAgreeM = 0.020;
        public double initAgreeRad = StrictMath.toRadians(1.0);
        public double initSeedM = 0.100;
        /** Sent again until the heading is this close: under {@link #headingJumpAutoRad}, which stops it after START. */
        public double initDoneRad = StrictMath.toRadians(3.0);
        /** The turret zero check: frames, agreement, distance from the pose, and the largest sigma. VERIFY */
        public int zeroFrames = 5;
        public double zeroAgreeRad = StrictMath.toRadians(2.0);
        public double zeroPoseM = 0.3;
        public double zeroMaxSigmaRad = StrictMath.toRadians(2.5);
        /** The footprint may be this far outside the field. */
        public double boundsMarginM = 0.050;
        /** A tilt state fits when its mean elevation residual is under this share of the state gap. */
        public double hiveFitShare = 0.3;
        /** A smoothed tilt this share of the state gap from its mean over about {@link #swingStillS} is a swing. */
        public double swingShare = 0.025; // MEASURE
        /** One frame's share of the smoothed tilt. */
        public double swingSmooth = 0.2;
        public double swingStillS = 2.0;
        /** From a swing that shows to the CELL at rest, at most (s). MEASURE */
        public double swingS = 3.0;
        /** The net correction one CELL's frames may make before its HIVE counts as tipping, and its leak time constant. */
        public double creepLimitM = 0.050;
        public double creepTauS = 1.0;
        /** One CELL in view decides the tilt state only while the position sigma is under this. */
        public double hiveSingleCellMaxSigmaM = 0.10;
    }

    /** What {@link QbLocalizer} passes in each loop besides the frame. */
    public static final class Context {
        /** The estimator's current offset over {@code T o odo} (m, m, rad), added to every prediction. */
        public double estOffXM;
        public double estOffYM;
        public double estOffHRad;
        /** Trust is LOST: only the first lock may use frames. */
        public boolean lost;
        public boolean seeded;
        /** A new seed re-arms the INIT refinement. */
        public int seedSeq;
        /** Field acceleration magnitude (m/s^2), for the pitch prior. */
        public double accelMps2;
        /** After START. */
        public boolean running;
    }

    /** One loop's result. */
    public static final class Out {
        public RejectReason reason = RejectReason.NONE;
        /** Sent to the estimator this loop, and accepted by it. */
        public boolean sent;
        public boolean accepted;
        /** A FULL solve used without its heading. */
        public boolean demoted;
        public TagSolver.Mode mode;
        public int tagMask;
        public int tagCount;
        public long captureNs;
        /** The solved pose at capture, and the heading it was predicted at. */
        public double xM;
        public double yM;
        public double hRad;
        public double predHRad;
        /** The std devs sent. */
        public double sxM;
        public double syM;
        public double sHRad;
        /** A first lock this loop: the pose now. */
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
        /** True turret angle minus the one an unchecked zero gives (rad), once enough frames agree; else NaN. */
        public double turretResidRad = Double.NaN;
        /** 1: a fresh frame shows a known tag; -1: fresh and shows none; 0: no fresh AprilTag frame. */
        public int tagView;

        void clear() {
            reason = RejectReason.NONE;
            sent = false;
            accepted = false;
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
            turretResidRad = Double.NaN;
            tagView = 0;
        }
    }

    /** The last few solved poses, for agreement tests. */
    private static final class Recent {
        private static final int CAPACITY = 8;
        private final long[] t = new long[CAPACITY];
        private final double[] x = new double[CAPACITY];
        private final double[] y = new double[CAPACITY];
        private final double[] h = new double[CAPACITY];
        private int n;

        /** Drops the samples more than {@code windowS} older than {@code ns}. */
        void expire(long ns, double windowS) {
            int kept = 0;
            for (int i = 0; i < n; i++) {
                if ((ns - t[i]) * 1e-9 <= windowS) {
                    move(i, kept++);
                }
            }
            n = kept;
        }

        void add(long ns, double xM, double yM, double hRad) {
            if (n == CAPACITY) {
                for (int i = 1; i < n; i++) {
                    move(i, i - 1);
                }
                n--;
            }
            t[n] = ns;
            x[n] = xM;
            y[n] = yM;
            h[n] = hRad;
            n++;
        }

        private void move(int from, int to) {
            t[to] = t[from];
            x[to] = x[from];
            y[to] = y[from];
            h[to] = h[from];
        }

        /** The newest {@code count} samples exist and agree pairwise. */
        boolean agree(int count, double withinM, double withinRad) {
            if (n < count) {
                return false;
            }
            for (int i = n - count; i < n; i++) {
                for (int j = i + 1; j < n; j++) {
                    double dx = x[i] - x[j];
                    double dy = y[i] - y[j];
                    if (Math.sqrt(dx * dx + dy * dy) > withinM || Angles.distance(h[i], h[j]) > withinRad) {
                        return false;
                    }
                }
            }
            return true;
        }
    }

    /** The chi-square limits at 99.7 % for 2 and 3 values. */
    static final double CHI2_2 = 11.8;
    static final double CHI2_3 = 14.2;
    private static final double G = 9.80665;

    private final Params p;
    private final CameraChain chain;
    private final TagSolver solver;
    private final HiveTagFit fit;
    private final Kalman3 k3 = new Kalman3();
    private final TagSolver.TagObs obs = new TagSolver.TagObs();
    private final TagSolver.Noise noise = new TagSolver.Noise();
    private final TagSolver.SolveResult res = new TagSolver.SolveResult();
    private final MechanismHistory.MechSample mech = new MechanismHistory.MechSample();
    private final CameraChain.CamPose cam = new CameraChain.CamPose();
    private final double[] odo3 = new double[3];
    /** The predicted best pose at capture. */
    private final double[] pred3 = new double[3];
    private final double[] pt3 = new double[3];
    private final double[] s9 = new double[9];
    private final double[] sInv9 = new double[9];
    private final double[] nu3 = new double[3];
    private final int[] keep = new int[LimelightInputs.MAX_TAGS];
    private final int[] estIds = new int[TagSolver.MAX_TAGS];
    private final Recent lockFrames = new Recent();
    private final Recent initFrames = new Recent();
    private final Recent zeroFrames = new Recent();
    /** The pose was LOST under this unchecked zero: a lock by it agrees with it, so no frame can check it. */
    private boolean zeroInPose;
    private int initSeq = -1;
    private boolean initDone;
    private boolean initSent;
    private HiveModel hives;
    /** The largest tag area of the frame (percent of the image). */
    private double areaPct;

    // -1 when no shot is armed
    private int goalHive = -1;
    private int goalCell = -1;

    public TagUpdate(Params params, CameraChain chain) {
        this.p = params;
        this.chain = chain;
        this.solver = new TagSolver(chain);
        this.fit = new HiveTagFit(params, chain);
    }

    /** Forgets every frame (a new OpMode). */
    public void clear() {
        lockFrames.n = 0;
        initFrames.n = 0;
        zeroFrames.n = 0;
        zeroInPose = false;
        initSeq = -1;
        initDone = false;
        initSent = false;
        goalHive = -1;
        goalCell = -1;
        fit.clear();
    }

    /** The armed shot's target CELL; -1, -1 when no shot is armed. */
    public void setGoal(int hive, int cell) {
        goalHive = hive;
        goalCell = cell;
    }

    public int goalHive() {
        return goalHive;
    }

    public int goalCell() {
        return goalCell;
    }

    /** One loop, after the estimator got this loop's odometry. */
    public void process(LocFrame in, Vision vision, OdomHistory oh, MechanismHistory mh, RangeLayer rl,
                        PoseUncertainty u, KineticPoseEstimator est, Context ctx, Out out, UpdateRecord rec) {
        out.clear();
        rec.clear();
        rec.source = UpdateRecord.SOURCE_TAG;
        fit.beginLoop();
        hives = in.hives;
        zeroInPose = !in.turretZeroChecked && in.turretZeroValid && (zeroInPose || ctx.lost);
        vision.update(in.limelight);
        out.tagView = tagView(in.limelight);
        if (out.tagView < 0 && !tagInPicture(in.limelight, vision.captureNs(), oh, mh, rl, ctx)) {
            out.tagView = 0;
        }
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
        long tCap = vision.captureNs();
        out.captureNs = tCap;
        long ageNs = ll.readNs - tCap;
        if (ageNs < 0 || ageNs * 1e-9 > p.maxAgeS || tCap < oh.oldestNs() || !oh.sample(tCap, odo3)) {
            return RejectReason.STALE;
        }
        if (!in.cameraPoseKnown() || !mh.sample(tCap, mech) || !mech.turretValid || !mech.liftValid) {
            return RejectReason.CAMERA_POSE_UNKNOWN;
        }
        if (in.signals.tiltState == TiltState.TILT_UNKNOWN || in.signals.tiltRad > p.tiltMaxRad) {
            return RejectReason.ROBOT_TILTED;
        }
        if (!rl.seeded() && !ctx.lost) {
            return RejectReason.CAMERA_POSE_UNKNOWN;
        }
        predictPose(ll, rl, ctx);

        int n = Math.min(ll.tagCount, LimelightInputs.MAX_TAGS);
        // an unchecked zero can be far off: point the camera at the tags first, or nothing below can fit them
        boolean checkZero = !in.turretZeroChecked && !zeroInPose;
        double zeroErr = checkZero ? turretErrorRad(ll, largestTag(ll, n)) : 0.0;
        // A hand zero, judged by one tag's bearing. Within 6 deg on a pose sure to 6 deg confirms it. Beyond both 6 deg
        // and the pose's 3 sigma it drops it: in INIT at once, on a placed robot; in a match the same error must also
        // show along another direction to the tag, as the pose's own error looks the same from one.
        boolean hand = in.turretZeroUntagged && !checkZero && !ctx.lost && !in.signals.headingSuspect;
        double handErr = Double.NaN;
        if (hand) {
            // an assumed HIVE side counts: only a right turret angle could confirm it, and the tag's height checks it
            int best = handTag(ll, n, tCap);
            if (best >= 0) {
                handErr = turretErrorRad(ll, best);
                double[] pc = u.matrix();
                double posRad = Math.sqrt(Math.max(pc[0], pc[4])) / handRangeM;
                double headRad = Math.sqrt(pc[8] + p.headFloorRad * p.headFloorRad);
                double sigma = HAND_SIGMAS * StrictMath.hypot(posRad, headRad);
                if (elevationFits(ll, best)) {
                    if (Math.abs(handErr) <= HAND_ZERO_OFF_RAD) {
                        if (sigma <= HAND_ZERO_OFF_RAD) {
                            noteZero(out, tCap, handErr);
                        }
                    } else if (Math.abs(handErr) > sigma) {
                        boolean twoTagsFar = handTags >= 2 && Math.abs(handErr) > HAND_ZERO_WILD_RAD;
                        if (!ctx.running || twoTagsFar || seenElsewhere(handErr)) {
                            noteZero(out, tCap, handErr);
                        }
                        return RejectReason.CAMERA_POSE_UNKNOWN; // no fix through what the pose can't explain
                    }
                }
            }
        }
        mech.turretRad += zeroErr;
        int left = fit.begin(ll, n, pred3[0], pred3[1], pred3[2], mech.turretRad, mech.liftM, tCap);
        if (left == 0) {
            return RejectReason.UNKNOWN_TAG;
        }
        double[] cov = u.matrix();
        boolean singleCellOk = !ctx.lost && Math.sqrt(Math.max(cov[0], cov[4])) <= p.hiveSingleCellMaxSigmaM;
        RejectReason hiveReason = RejectReason.NONE;
        for (int hive = TagMap.HIVE_RED; hive <= TagMap.HIVE_BLUE; hive++) {
            if (fit.cells(hive) == 0) {
                continue;
            }
            RejectReason why = hiveGate(hive, singleCellOk, in.match.alliance, tCap);
            if (why != RejectReason.NONE) {
                left -= fit.drop(hive);
                if (hiveReason == RejectReason.NONE || why.code < hiveReason.code) {
                    hiveReason = why;
                }
            }
        }
        if (left == 0) {
            return hiveReason;
        }
        fit.noteSingleCell();
        if (p.preferGoalTags && goalHive >= 0) {
            keepGoalTags(ll, n);
        }

        // the rate gates, over the exposure and latency window
        long from = tCap - (long) (p.exposureS * 1e9);
        long to = ll.readNs;
        if (maxCamYawRate(oh, mh, from, to) > p.maxCamYawRateRadPerS) {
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
        takeTags(ll, n, out);
        if (obs.count == 0) {
            return RejectReason.TOO_FAR;
        }

        // the solve
        double prX = pred3[0];
        double prY = pred3[1];
        double prH = pred3[2];
        TagSolver.Mode mode = TagSolver.chooseMode(obs, p.fullBaselineM, p.minTagPx);
        double sThetaPred = Math.sqrt(cov[8] + p.headFloorRad * p.headFloorRad);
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
        out.iterations = res.iterations;
        out.mode = res.mode;
        if (!ok || !(res.rmsRad <= p.maxResidRad)) {
            return RejectReason.RESIDUAL_TOO_BIG;
        }
        if (Math.abs(res.dPitchRad) > p.pitchSolveOffK * noise.sigmaPitchRad) {
            return RejectReason.PITCH_SOLVE_OFF;
        }
        if (outOfBounds(res.xM, res.yM, res.hRad)) {
            return RejectReason.OUT_OF_BOUNDS;
        }
        if (checkZero) {
            // The tags give the camera's yaw in the field, and the odometry pose the robot's: no tag has moved it since
            // this zero was found. Only FULL does without the position. Two tags, so that a misread one does not fit.
            double dx = res.xM - prX;
            double dy = res.yM - prY;
            double camVar = res.mode == TagSolver.Mode.FULL ? res.cov9[8]
                    : Math.max(cov[0], cov[4]) / (res.avgRangeM * res.avgRangeM);
            if (obs.count >= 2 && Math.sqrt(sThetaPred * sThetaPred + camVar) <= p.zeroMaxSigmaRad
                    && !in.signals.headingSuspect && dx * dx + dy * dy <= p.zeroPoseM * p.zeroPoseM) {
                double err = Angles.normalize(zeroErr + res.hRad - prH);
                noteZero(out, tCap, err);
            }
            return RejectReason.CAMERA_POSE_UNKNOWN;
        }
        if (hand && ctx.running && obs.count >= 2 && !Double.isNaN(handErr)) {
            double dx = res.xM - prX;
            double dy = res.yM - prY;
            boolean full = res.mode == TagSolver.Mode.FULL; // any other holds the heading, so it can't show the turret
            double camVar = full ? res.cov9[8] : Math.max(cov[0], cov[4]) / (res.avgRangeM * res.avgRangeM);
            if (Math.sqrt(sThetaPred * sThetaPred + camVar) <= p.zeroMaxSigmaRad
                    && dx * dx + dy * dy <= p.zeroPoseM * p.zeroPoseM) {
                noteZero(out, tCap, full ? Angles.normalize(res.hRad - prH) : handErr);
            }
        }

        // the std devs to send; in XY mode the heading is held at the prediction
        double sx = Math.sqrt(Math.max(0.0, res.cov9[0]));
        double sy = Math.sqrt(Math.max(0.0, res.cov9[4]));
        double vTerm = Double.isNaN(speed) ? 0.0 : speed * p.sigmaTimeS;
        sx = Math.max(Math.sqrt(sx * sx + vTerm * vTerm), p.posFloorM);
        sy = Math.max(Math.sqrt(sy * sy + vTerm * vTerm), p.posFloorM);
        // no heading through an unproven turret angle: the pose would absorb its error and then agree with it
        boolean full = res.mode == TagSolver.Mode.FULL && !in.turretZeroUntagged;
        if (full && p.headingJumpEnabled && ctx.running) {
            double limit = in.match.opModeKind == MatchInputs.Kind.AUTO ? p.headingJumpAutoRad : p.headingJumpTeleopRad;
            out.demoted = Math.abs(Angles.normalize(res.hRad - prH)) > limit;
            full = !out.demoted;
        }
        double sh = p.xyHeadingStdRad;
        double solvedH = prH;
        if (full) {
            double half = 0.5 * p.backlashRad;
            sh = Math.max(Math.sqrt(Math.max(0.0, res.cov9[8]) + half * half), p.headFloorRad);
            solvedH = res.hRad;
        }
        out.xM = res.xM;
        out.yM = res.yM;
        out.hRad = solvedH;
        out.predHRad = prH;
        out.sxM = sx;
        out.syM = sy;
        out.sHRad = sh;
        rec.nu = res.xM - prX;
        rec.dof = full ? 3 : 2;
        out.d2 = d2(cov, sx, sy, sh, res.xM - prX, res.yM - prY, Angles.normalize(solvedH - prH), full);
        rec.d2 = out.d2;
        if (p.d2GateEnabled && !(out.d2 <= (full ? CHI2_3 : CHI2_2))) {
            return RejectReason.TAG_INCONSISTENT;
        }

        if (ctx.lost) {
            firstLock(full, tCap, solvedH, sx, sy, sh, rl, u, est, out, rec);
            return RejectReason.NONE;
        }
        if (in.inInit()) {
            return initRefine(full, ctx, tCap, sx, sy, sh, u, est, out, rec);
        }
        RejectReason estReason = send(est, res.xM, res.yM, solvedH, tCap, areaPct, sx, sy, sh, full, u, out, rec);
        return estReason == RejectReason.NONE && out.demoted ? RejectReason.HEADING_JUMP : estReason;
    }

    /** Fills {@link #pred3} with {@code T o odo(t_cap)} plus the estimator's offset. */
    private void predictPose(LimelightInputs ll, RangeLayer rl, Context ctx) {
        double botpose = ll.botpose[0] + ll.botpose[1] + ll.botpose[5];
        if (ctx.lost && ll.botposeTagCount > 0 && !Double.isNaN(botpose) && !Double.isInfinite(botpose)) {
            // the Limelight's own fix (FTC field frame, m and deg; VERIFY) starts the first lock's solve, because 3
            // Gauss-Newton steps need a start near the truth
            FieldFrames.ftcToF(ll.botpose[0], ll.botpose[1], StrictMath.toRadians(ll.botpose[5]), pred3);
            return;
        }
        rl.toField(odo3[0], odo3[1], odo3[2], pred3);
        pred3[0] += ctx.estOffXM;
        pred3[1] += ctx.estOffYM;
        pred3[2] = Angles.normalize(pred3[2] + ctx.estOffHRad);
    }

    private int tagView(LimelightInputs ll) {
        if (ll.frameKey != viewKey) {
            viewKey = ll.frameKey;
            viewNs = ll.readNs;
        }
        if (!ll.connected || ll.pipeline != p.aprilTagPipeline || ll.readNs - viewNs > VIEW_FRESH_NS) {
            return 0;
        }
        return ll.valid && largestTag(ll, Math.min(ll.tagCount, LimelightInputs.MAX_TAGS)) >= 0 ? 1 : -1;
    }

    /** The believed pose puts a tag of the goal HIVE (none picked: of either) well inside the camera's picture. */
    private boolean tagInPicture(LimelightInputs ll, long tNs, OdomHistory oh, MechanismHistory mh, RangeLayer rl,
                                 Context ctx) {
        if (ctx.lost || !rl.seeded() || !oh.sample(tNs, odo3) || !mh.sample(tNs, mech) || !mech.turretValid
                || !mech.liftValid) {
            return false;
        }
        predictPose(ll, rl, ctx);
        chain.cameraInField(pred3[0], pred3[1], pred3[2], mech.turretRad, mech.liftM, 0.0, cam);
        double[] r = cam.r;
        for (int id = TagMap.ID_MIN; id <= TagMap.ID_MAX; id++) {
            int hive = TagMap.hiveOf(id);
            if (goalHive >= 0 && hive != goalHive || hives.confidence(hive) < HiveModel.ASSUMED
                    || hives.midTip(hive, tNs) || !TagMap.center(id, hives.audUp(hive), pt3)
                    || !TagMap.normal(id, hives.audUp(hive), face3)) {
                continue;
            }
            double vx = pt3[0] - cam.xM;
            double vy = pt3[1] - cam.yM;
            double vz = pt3[2] - cam.zM;
            double d = Math.sqrt(vx * vx + vy * vy + vz * vz);
            double ahead = r[0] * vx + r[3] * vy + r[6] * vz;
            if (d <= IN_PICTURE_M && ahead > 0.0
                    && Math.abs(r[1] * vx + r[4] * vy + r[7] * vz) <= IN_PICTURE_TAN_X * ahead
                    && Math.abs(r[2] * vx + r[5] * vy + r[8] * vz) <= IN_PICTURE_TAN_Y * ahead
                    && -(face3[0] * vx + face3[1] * vy + face3[2] * vz) >= IN_PICTURE_FACE_COS * d) {
                return true;
            }
        }
        return false;
    }

    /**
     * The same bearing error was seen before along a clearly other field direction to the tag: a pose error changes
     * with that direction, a turret error does not.
     */
    private boolean seenElsewhere(double err) {
        if (Double.isNaN(witnessErr) || Math.abs(Angles.normalize(err - witnessErr)) > p.zeroAgreeRad) {
            witnessErr = err;
            witnessBearing = handBearingRad;
            return false;
        }
        return Math.abs(Angles.normalize(handBearingRad - witnessBearing)) >= WITNESS_BEARING_RAD;
    }

    private void noteZero(Out out, long tCap, double err) {
        zeroFrames.expire(tCap, p.firstLockWindowS);
        zeroFrames.add(tCap, 0.0, 0.0, err);
        if (zeroFrames.agree(p.zeroFrames, 1.0, p.zeroAgreeRad)) {
            out.turretResidRad = err;
        }
    }

    private static int largestTag(LimelightInputs ll, int n) {
        int best = -1;
        for (int i = 0; i < n; i++) {
            if (TagMap.valid(ll.tagId[i]) && (best < 0 || ll.taPct[i] > ll.taPct[best])) {
                best = i;
            }
        }
        return best;
    }

    /** The largest tag of a HIVE whose side is believed and that is not mid-TIP (-1: none); counts them all. */
    private int handTag(LimelightInputs ll, int n, long tCap) {
        int best = -1;
        handTags = 0;
        for (int i = 0; i < n; i++) {
            if (!TagMap.valid(ll.tagId[i])) {
                continue;
            }
            int hive = TagMap.hiveOf(ll.tagId[i]);
            if (hives.confidence(hive) >= HiveModel.ASSUMED && !hives.midTip(hive, tCap)) {
                handTags++;
                if (best < 0 || ll.taPct[i] > ll.taPct[best]) {
                    best = i;
                }
            }
        }
        return best;
    }

    /** The turret turn (rad) that points the camera at tag {@code i} as it was seen, from {@link #pred3}. */
    private double turretErrorRad(LimelightInputs ll, int i) {
        if (i < 0) {
            return 0.0;
        }
        TagMap.center(ll.tagId[i], hives.audUp(TagMap.hiveOf(ll.tagId[i])), pt3);
        double ry = -StrictMath.tan(Vision.txRad(ll, i));
        double rz = StrictMath.tan(Vision.tyRad(ll, i));
        double err = 0.0;
        for (int k = 0; k < 4; k++) { // the lens moves a little with the turret
            chain.cameraInField(pred3[0], pred3[1], pred3[2], mech.turretRad + err, mech.liftM, 0.0, cam);
            double[] r = cam.r;
            double seen = StrictMath.atan2(r[3] + r[4] * ry + r[5] * rz, r[0] + r[1] * ry + r[2] * rz);
            err += Angles.normalize(StrictMath.atan2(pt3[1] - cam.yM, pt3[0] - cam.xM) - seen);
        }
        handRangeM = StrictMath.hypot(pt3[0] - cam.xM, pt3[1] - cam.yM);
        handBearingRad = StrictMath.atan2(pt3[1] - cam.yM, pt3[0] - cam.xM);
        return Angles.normalize(err);
    }

    /** After {@link #turretErrorRad}: the tag is seen as high as the believed HIVE side puts it. */
    private boolean elevationFits(LimelightInputs ll, int i) {
        double ry = -StrictMath.tan(Vision.txRad(ll, i));
        double rz = StrictMath.tan(Vision.tyRad(ll, i));
        double[] r = cam.r;
        double seen = StrictMath.atan2(r[6] + r[7] * ry + r[8] * rz,
                StrictMath.hypot(r[0] + r[1] * ry + r[2] * rz, r[3] + r[4] * ry + r[5] * rz));
        return Math.abs(seen - StrictMath.atan2(pt3[2] - cam.zM, handRangeM)) <= HAND_ELEVATION_RAD;
    }

    /** Reports the tilt-state fit of one HIVE's tags, and says why they may not be used. */
    private RejectReason hiveGate(int hive, boolean singleCellOk, Alliance alliance, long tCap) {
        // report first: a fit that disagrees with a confirmed state (or fits neither) opens the mid-tip window
        int believed = !hives.confident(hive) ? -1 : hives.audUp(hive) ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
        int state = fit.fitState(hive, singleCellOk, believed);
        if (state >= 0) {
            hives.reportFit(hive, state, tCap);
        }
        fit.creepStep(hive, hives.tips(hive));
        if (!hives.confident(hive)) {
            return RejectReason.HIVE_STATE_UNKNOWN;
        }
        if (hives.midTip(hive, tCap) || state == HiveModel.FIT_NEITHER) {
            return RejectReason.TAG_ON_MOVING_CELL;
        }
        boolean opponent = (hive == TagMap.HIVE_RED) != (alliance == Alliance.RED);
        return opponent && !p.useOpponentHiveTags ? RejectReason.HIVE_STATE_UNKNOWN : RejectReason.NONE;
    }

    /** Drops every tag off the goal CELL when at least two are on it. */
    private void keepGoalTags(LimelightInputs ll, int n) {
        int goalTags = 0;
        for (int i = 0; i < n; i++) {
            if (onGoal(ll, i)) {
                goalTags++;
            }
        }
        for (int i = 0; i < n && goalTags >= 2; i++) {
            fit.dropped[i] = !onGoal(ll, i);
        }
    }

    private boolean onGoal(LimelightInputs ll, int i) {
        return fit.on(i, goalHive) && TagMap.cellOf(ll.tagId[i]) == goalCell;
    }

    /** Fills {@link #obs} with the largest kept tags in range, at their map points in the believed tilt states. */
    private void takeTags(LimelightInputs ll, int n, Out out) {
        int kept = 0;
        for (int i = 0; i < n; i++) {
            if (fit.dropped[i]) {
                continue;
            }
            int b = kept++;
            while (b > 0 && ll.taPct[keep[b - 1]] < ll.taPct[i]) {
                keep[b] = keep[b - 1];
                b--;
            }
            keep[b] = i;
        }
        obs.clear();
        areaPct = 0.0;
        chain.cameraInField(pred3[0], pred3[1], pred3[2], mech.turretRad, mech.liftM, 0.0, cam);
        for (int k = 0; k < Math.min(kept, TagSolver.MAX_TAGS); k++) {
            int i = keep[k];
            int id = ll.tagId[i];
            TagMap.center(id, hives.audUp(TagMap.hiveOf(id)), pt3);
            double dx = pt3[0] - cam.xM;
            double dy = pt3[1] - cam.yM;
            double dz = pt3[2] - cam.zM;
            double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
            double size = Vision.tagSizePx(ll, i);
            if (Double.isNaN(size)) {
                size = 54.0 / Math.max(range, 1e-3); // about 54 px at 1 m
            }
            if (range > p.maxRangeM || size < p.minTagPx) {
                continue;
            }
            obs.add(id, Vision.txRad(ll, i), Vision.tyRad(ll, i), pt3[0], pt3[1], pt3[2], size);
            out.tagMask |= TagMap.bit(id);
            areaPct = Math.max(areaPct, ll.taPct[i]);
        }
        out.tagCount = obs.count;
    }

    private RejectReason send(KineticPoseEstimator est, double x, double y, double h, long tCap, double area, double sx,
                              double sy, double sh, boolean full, PoseUncertainty u, Out out, UpdateRecord rec) {
        System.arraycopy(obs.id, 0, estIds, 0, obs.count);
        est.visionTags(estIds, obs.count);
        int d = est.addVision(QbLocalizer.ftcX(x, y), QbLocalizer.ftcY(x, y), QbLocalizer.ftcHeading(h), tCap, obs.count,
                res.avgRangeM / QbLocalizer.INCH_M, area, sy / QbLocalizer.INCH_M, sx / QbLocalizer.INCH_M, sh);
        out.sent = true;
        if (d == KineticPoseEstimator.ACCEPTED) {
            out.accepted = true;
            rec.accepted = true;
            u.tagAccepted(sx * sx, sy * sy, full ? sh * sh : Double.POSITIVE_INFINITY);
            return RejectReason.NONE;
        }
        RejectReason r = RejectReason.fromEstimator(d);
        return r == null ? RejectReason.EST_DISABLED : r;
    }

    /** While LOST: enough agreeing FULL frames, each carried to now by the odometry, set the pose. */
    private void firstLock(boolean full, long tCap, double solvedH, double sx, double sy, double sh, RangeLayer rl,
                           PoseUncertainty u, KineticPoseEstimator est, Out out, UpdateRecord rec) {
        if (!full) {
            lockFrames.n = 0;
            return;
        }
        double offH = Angles.normalize(solvedH - odo3[2]);
        double c = StrictMath.cos(offH);
        double s = StrictMath.sin(offH);
        double offX = res.xM - (c * odo3[0] - s * odo3[1]);
        double offY = res.yM - (s * odo3[0] + c * odo3[1]);
        double x = offX + c * rl.odoX() - s * rl.odoY();
        double y = offY + s * rl.odoX() + c * rl.odoY();
        double h = Angles.normalize(rl.odoH() + offH);
        lockFrames.expire(tCap, p.firstLockWindowS);
        lockFrames.add(tCap, x, y, h);
        if (!lockFrames.agree(p.firstLockFrames, p.firstLockAgreeM, p.firstLockAgreeRad)) {
            return;
        }
        out.firstLock = true;
        out.lockXM = x;
        out.lockYM = y;
        out.lockHRad = h;
        u.resetDiagonal(sx, sy, sh);
        est.reset(QbLocalizer.ftcX(x, y), QbLocalizer.ftcY(x, y), QbLocalizer.ftcHeading(h));
        lockFrames.n = 0;
        rec.accepted = true;
    }

    /** In INIT: the mean of enough agreeing FULL frames near the seed goes to the estimator until its heading fits. */
    private RejectReason initRefine(boolean full, Context ctx, long tCap, double sx, double sy, double sh,
                                    PoseUncertainty u, KineticPoseEstimator est, Out out, UpdateRecord rec) {
        Recent f = initFrames;
        if (ctx.seedSeq != initSeq) {
            initSeq = ctx.seedSeq;
            f.n = 0;
            initDone = false;
            initSent = false;
        }
        if (initDone || !full || !ctx.seeded) {
            return RejectReason.NONE;
        }
        double dx = res.xM - pred3[0];
        double dy = res.yM - pred3[1];
        if (Math.sqrt(dx * dx + dy * dy) > p.initSeedM) {
            f.n = 0;
            return RejectReason.NONE;
        }
        f.add(tCap, res.xM, res.yM, res.hRad);
        int need = p.initFrames;
        if (!f.agree(need, p.initAgreeM, p.initAgreeRad)) {
            return RejectReason.NONE;
        }
        double mx = 0;
        double my = 0;
        double mh = 0;
        int first = f.n - need;
        for (int i = first; i < f.n; i++) {
            mx += f.x[i];
            my += f.y[i];
            mh += Angles.normalize(f.h[i] - f.h[first]);
        }
        mx /= need;
        my /= need;
        mh = Angles.normalize(f.h[first] + mh / need);
        if (initSent && Math.abs(Angles.normalize(mh - pred3[2])) <= p.initDoneRad) {
            initDone = true;
            return RejectReason.NONE;
        }
        // one frame's std devs: frames from a still robot are not independent
        RejectReason why = send(est, mx, my, mh, tCap, 0.0, sx, sy, sh, true, u, out, rec);
        initSent |= out.accepted;
        out.initRefined = out.accepted;
        return why;
    }

    /** The squared Mahalanobis distance of the solve from the prediction. */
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

    /** The footprint is more than the margin outside the field, or the center is inside the HIVE frame. */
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
            double lo = FieldFrames.WALL_LOW_M - p.boundsMarginM;
            double hi = FieldFrames.WALL_HIGH_M + p.boundsMarginM;
            if (cx < lo || cy < lo || cx > hi || cy > hi) {
                return true;
            }
        }
        return false;
    }

    /** The camera's largest yaw rate in the field over [from, to]: the robot turn plus the turret turn. */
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

    /** Tells the creep guard what correction this loop's accepted frame made (field frame). */
    public void noteCorrection(double dx, double dy) {
        fit.noteCorrection(dx, dy, hives);
    }
}
