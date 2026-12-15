package org.firstinspires.ftc.teamcode.localization;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.subsystems.WallSensors;

/**
 * Queen Bee's localizer (LOCALIZATION.md 4, 12, 16): runs steps 5a to 5k in order each loop, owns the correction offset
 * {@code T} ({@link RangeLayer}) and the pinned {@link KineticPoseEstimator} ("Fused").
 * <ol type="a">
 *   <li>histories: odometry (the guard's accepted or held pose, {@link LocSignals}) and the turret and lift;</li>
 *   <li>health: PINPOINT_LOST after {@code PINPOINT_LOST_S} without an accepted reading (or a pod fault),
 *       PINPOINT_BACK after {@code PINPOINT_BACK_S} of accepted readings (re-seed: position held, the IMU's turn
 *       applied, 0.3 m and 5 deg, {@code est.reset}, heading SUSPECT), a confirmed reset jump absorbed into {@code T},
 *       the rate band (process noise x4);</li>
 *   <li>predict ({@link PoseUncertainty});</li>
 *   <li>the IMU heading update in IMU mode (the guards decide the mode, G1);</li>
 *   <li>the range layer: contact anchors (at most 1), then walls FRONT, LEFT, REAR, RIGHT (at most 4);</li>
 *   <li>{@code est.addOdometry(T o odo)} in FTC-frame inches at the Pinpoint's sample time (the loop clock's base);</li>
 *   <li>{@link TagUpdate}: at most one {@code addVision};</li>
 *   <li>APPLY only: the estimator's correction folded into {@code T}; the next loop takes no range update, and
 *       {@code EST_FOLD_MISSED} is inferred when the fold was not absorbed (G20);</li>
 *   <li>{@link PoseState}: best pose = {@code T o odo} plus the estimator's offset, velocity and acceleration,
 *       covariance, ages, trust;</li>
 *   <li>{@link PoseViews};</li>
 *   <li>{@link DriftMeter} and the update records.</li>
 * </ol>
 * Every source is behind its {@code QbTuning.Loc} switch ({@code TAGS_ENABLED}, {@code WALL_ENABLED},
 * {@code ANCHORS_ENABLED}); with all of them off the best pose equals the M1 {@code OdometryOnlyPose} bit for bit
 * (the same arithmetic in the same order, and an estimator offset of exactly 0). Tunables are read only through the
 * step-3 {@link TuningView}; a changed {@code EST_*} value is pushed to the estimator's setters. The estimator's
 * {@code send()} is never called here (step 15 through {@code KineticPort.estimator}). No allocation after
 * construction. Pure Java.
 */
public final class QbLocalizer implements FieldPoseEstimator {
    /** Meters per inch: exact by definition (the same value as {@code FieldFrames}; the estimator speaks inches). */
    public static final double INCH_M = 0.0254;
    /**
     * The smallest estimator correction folded into T, in the estimator's units (inches, heading weighted by
     * {@link #FOLD_HEADING_WEIGHT} per radian): twice the pinned estimator's floor for looking for an applied
     * correction (0.002 of its units), so every fold is one it recognizes and absorbs. A smaller correction stays in the
     * estimator's offset, which the best pose includes, so nothing is lost or counted twice.
     */
    static final double FOLD_MIN_SIZE = 0.004;
    /** The pinned estimator's heading weight for that size (its units per radian). */
    static final double FOLD_HEADING_WEIGHT = 10.0;

    /** The record slots of one loop: anchor, 4 walls ({@code WallSensorInputs} order), IMU heading, tag, fold. */
    public static final int REC_ANCHOR = 0;
    public static final int REC_WALL = 1;
    public static final int REC_IMU = 5;
    public static final int REC_TAG = 6;
    public static final int REC_FOLD = 7;
    public static final int RECORDS = 8;

    /** {@link PoseState#lastUpdateKind} per {@code UpdateRecord.SOURCE_*} (constants: nothing allocates). */
    private static final String[] KINDS = {"", "TAG", "WALL", "ANCHOR", "IMU_HEADING", "FOLD", "RESEED"};

    private static final double DEG = Math.PI / 180.0;
    /** The covariance a confirmed Pinpoint reset adds (6.2: diag((50 mm)^2, (50 mm)^2, (3 deg)^2)). */
    private static final double RESET_INFLATE_POS_M = 0.050;
    private static final double RESET_INFLATE_HEAD_RAD = 3.0 * DEG;
    /** The process-noise factor while the Pinpoint's rate is outside its band (6.2 PINPOINT_RATE: "x4"). */
    private static final double RATE_OUT_NOISE_K = 4.0;

    // ------------------------------------------------------------------------------------------------ parts
    private final Kalman3 k3 = new Kalman3();
    private final PoseUncertainty unc = new PoseUncertainty(k3);
    private final RangeLayer range = new RangeLayer(unc, k3);
    private final OdomHistory odomHistory = new OdomHistory();
    private final MechanismHistory mechHistory = new MechanismHistory();
    private final CameraChain chain = CameraChain.fromConfig();
    private final TagUpdate.Params tagParams = new TagUpdate.Params();
    private final TagUpdate tags = new TagUpdate(tagParams, chain);
    private final TagUpdate.Context tagCtx = new TagUpdate.Context();
    private final TagUpdate.Out tagOut = new TagUpdate.Out();
    private final Vision vision = new Vision();
    private final WallUpdate.Params wallParams = new WallUpdate.Params();
    private final WallUpdate walls = new WallUpdate(wallParams);
    private final WallUpdate.Motion motion = new WallUpdate.Motion();
    private final WallSensors wallSensors = new WallSensors();
    private final ContactAnchors.Params anchorParams = new ContactAnchors.Params();
    private final ContactAnchors anchors = new ContactAnchors(anchorParams);
    private final PoseViews views = new PoseViews();
    private final DriftMeter drift = new DriftMeter();
    private final KineticPoseEstimator est;
    private final UpdateRecord[] records = new UpdateRecord[RECORDS];
    private final UpdateRecord[] wallRecords = new UpdateRecord[WallSensorInputs.FACES];
    private final RangeLayer.Gate openGate = new RangeLayer.Gate();
    private final double[] p9 = new double[9];
    private final double[] v2 = new double[2];
    private final Tuning tun;

    // ------------------------------------------------------------------------------------------------ state
    private final PoseSeed pendingSeed = new PoseSeed();
    private boolean seedPending;
    private int seedSeq;
    private boolean everSeeded;
    private boolean seededThisLoop;

    private boolean haveOdo;
    private double lastOdoX;
    private double lastOdoY;
    private double lastOdoH;
    private long lastAcceptedNs = Long.MIN_VALUE;
    private int lastResetCount = Integer.MIN_VALUE;

    private boolean pinpointLost;
    private long readySinceNs = Long.MIN_VALUE;
    private double lostBestX;
    private double lostBestY;
    private double lostBestH;
    private double lostImuYaw = Double.NaN;
    private double lastImuYaw = Double.NaN;
    private boolean ownSuspect;

    // best pose of the last loop (frame F) and its parts
    private double bestX;
    private double bestY;
    private double bestH;
    private double tPoseX;
    private double tPoseY;
    private double tPoseH;
    private double ftcPassedX;
    private double ftcPassedY;
    private double ftcPassedH;
    private boolean estFed;

    // velocity and acceleration filters
    private double vx;
    private double vy;
    private double ax;
    private double ay;
    private double lastVx;
    private double lastVy;
    private boolean velInit;

    // fold inference (G20)
    private boolean foldPending;
    private double foldFtcX;
    private double foldFtcY;
    private double offBeforeFoldX;
    private double offBeforeFoldY;
    private long foldMissed;
    private long folds;

    // estimator starvation
    private long estRefusingSinceNs = Long.MIN_VALUE;
    private boolean starvedRaised;

    // ages
    private long lastTagNs = Long.MIN_VALUE;
    private final long[] lastWallNs = {Long.MIN_VALUE, Long.MIN_VALUE, Long.MIN_VALUE, Long.MIN_VALUE};
    private long lastAnchorNs = Long.MIN_VALUE;
    private int fixTagMask;
    private RejectReason lastReject = RejectReason.NONE;
    private double corrTotX;
    private double corrTotY;
    private double corrTotH;
    private boolean prevBestValid;
    private PoseState.HeadingSource lastHeadingMode = PoseState.HeadingSource.PINPOINT;

    // mechanism zeros (M5 TurretZero and LiftMachine own them; settable until LocFrame carries the angles)
    private double turretZeroRad;
    private long liftZeroCounts;

    // operation counts for the last loop (LocOpCountTest)
    private int opRangeUpdates;
    private int opAnchorUpdates;
    private int opImuUpdates;
    private int opVision;
    private boolean pedroFollowing;
    private boolean flowerDockWanted;

    /** A localizer reading its tunables through {@code view} (slots looked up once, here). */
    public QbLocalizer(TuningView view) {
        tun = new Tuning(view);
        for (int i = 0; i < RECORDS; i++) {
            records[i] = new UpdateRecord();
        }
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            wallRecords[f] = records[REC_WALL + f];
        }
        est = Vision.newEstimator(FieldFrames.HALF_M / INCH_M, TagMap.ID_MIN, TagMap.COUNT);
        tun.refresh(true);
    }

    // ------------------------------------------------------------------------------------------------ frames

    /** FTC-frame x (in) of an F point (m): {@code x_ftc = S/2 - y_F}. */
    public static double ftcX(double xM, double yM) {
        return (FieldFrames.HALF_M - yM) / INCH_M;
    }

    /** FTC-frame y (in) of an F point (m): {@code y_ftc = x_F - S/2}. */
    public static double ftcY(double xM, double yM) {
        return (xM - FieldFrames.HALF_M) / INCH_M;
    }

    /** FTC-frame heading of an F heading: {@code psi_ftc = psi_F + 90 deg}. */
    public static double ftcHeading(double hRad) {
        return Angles.normalize(hRad + 0.5 * Math.PI);
    }

    // ------------------------------------------------------------------------------------------------ API

    @Override
    public void seed(PoseSeed s) {
        if (s == null || !s.valid()) {
            return;
        }
        pendingSeed.copyFrom(s);
        seedPending = true;
    }

    /** The pinned estimator (step 15 publishes it through {@code KineticPort.estimator}). */
    public KineticPoseEstimator estimator() {
        return est;
    }

    /** Pedro is following a path (no snap of the Pedro view; PedroBridge sets it each loop). */
    public void setPedroFollowing(boolean following) {
        pedroFollowing = following;
    }

    /** The drive is docking at a FLOWER (FLOWER_DOCK anchor; refused while FLOWER_DOCK_ENABLED is false). */
    public void setFlowerDockWanted(boolean wanted) {
        flowerDockWanted = wanted;
    }

    /**
     * The turret zero (rad at raw count 0) and the lift zero (counts at the lower stop) [VERIFY M5: TurretZero and
     * LiftMachine own them; LocFrame carries only their valid flags in M3].
     */
    public void setMechanismZeros(double turretZeroRad, long liftZeroCounts) {
        this.turretZeroRad = turretZeroRad;
        this.liftZeroCounts = liftZeroCounts;
    }

    /** The NOT_GOAL_TAG target (shot armed) or -1, -1. */
    public void setGoalCell(int hive, int cell) {
        tags.setGoal(hive, cell);
    }

    public PoseViews views() {
        return views;
    }

    public DriftMeter driftMeter() {
        return drift;
    }

    public PoseUncertainty uncertainty() {
        return unc;
    }

    public RangeLayer rangeLayer() {
        return range;
    }

    public TagUpdate tagUpdate() {
        return tags;
    }

    public TagUpdate.Out tagOut() {
        return tagOut;
    }

    public WallUpdate wallUpdate() {
        return walls;
    }

    public WallSensors wallSensors() {
        return wallSensors;
    }

    public ContactAnchors contactAnchors() {
        return anchors;
    }

    public OdomHistory odomHistory() {
        return odomHistory;
    }

    public MechanismHistory mechanismHistory() {
        return mechHistory;
    }

    /** This loop's update record {@code i} ({@link #REC_ANCHOR} ...). */
    public UpdateRecord record(int i) {
        return records[i];
    }

    /** The best pose has been seeded (INIT confirm, START re-assert, re-seed, or first lock) in this OpMode. */
    public boolean seeded() {
        return range.seeded();
    }

    /** A seed landed on this loop (no path may start on it, the M1 start rule). */
    public boolean seededThisLoop() {
        return seededThisLoop;
    }

    public boolean pinpointLost() {
        return pinpointLost;
    }

    public long foldsMissed() {
        return foldMissed;
    }

    public long folds() {
        return folds;
    }

    /** Range updates applied last loop (walls). */
    public int lastRangeUpdates() {
        return opRangeUpdates;
    }

    public int lastAnchorUpdates() {
        return opAnchorUpdates;
    }

    public int lastImuUpdates() {
        return opImuUpdates;
    }

    /** {@code addVision} calls last loop. */
    public int lastVisionCalls() {
        return opVision;
    }

    /** A new OpMode: no seed, empty histories (the estimator's counts are kept by its own reset). */
    public void reset() {
        seedPending = false;
        everSeeded = false;
        seededThisLoop = false;
        range.clear();
        odomHistory.clear();
        mechHistory.clear();
        walls.clear();
        wallSensors.clear();
        anchors.clear();
        tags.clear();
        vision.clear();
        views.reset();
        drift.reset();
        haveOdo = false;
        pinpointLost = false;
        readySinceNs = Long.MIN_VALUE;
        lastAcceptedNs = Long.MIN_VALUE;
        lastResetCount = Integer.MIN_VALUE;
        ownSuspect = false;
        velInit = false;
        foldPending = false;
        estFed = false;
        lastTagNs = Long.MIN_VALUE;
        lastAnchorNs = Long.MIN_VALUE;
        for (int f = 0; f < lastWallNs.length; f++) {
            lastWallNs[f] = Long.MIN_VALUE;
        }
        corrTotX = 0;
        corrTotY = 0;
        corrTotH = 0;
        prevBestValid = false;
        lastReject = RejectReason.NONE;
        fixTagMask = 0;
    }

    // ------------------------------------------------------------------------------------------------ the loop

    @Override
    public void update(LocFrame in, PoseState out) {
        tun.refresh(false);
        LoopContext ctx = in.ctx;
        long nowNs = ctx != null ? ctx.nowNs : 0L;
        double dt = ctx != null ? ctx.dtCappedS : 0.02;
        LocSignals sig = in.signals;
        OdometryInputs odo = in.odometry;
        if (in.hives != null) {
            in.hives.setLimits(tun.hiveFrames, tun.hiveConfirmS, tun.hiveTipS);
        }
        for (int i = 0; i < RECORDS; i++) {
            records[i].clear();
        }
        opRangeUpdates = 0;
        opAnchorUpdates = 0;
        opImuUpdates = 0;
        opVision = 0;
        boolean relocalized = false;

        // --- 5a: the odometry reading (the guard's accepted or held pose) and the histories
        boolean accepted;
        double ox;
        double oy;
        double oh;
        if (sig != null) {
            accepted = sig.odomAccepted;
            ox = sig.odomXM;
            oy = sig.odomYM;
            oh = sig.odomHeadingRad;
        } else {
            ox = odo.xMm * 0.001;
            oy = odo.yMm * 0.001;
            oh = odo.headingRad;
            accepted = odo.connected && odo.status == OdometryInputs.Status.READY && finite(ox) && finite(oy)
                    && finite(oh);
        }
        if (!accepted && haveOdo) {
            ox = lastOdoX; // hold the last good pose (6.2 coast)
            oy = lastOdoY;
            oh = lastOdoH;
        }
        if (accepted) {
            odomHistory.push(odo.sampleNs, ox, oy, oh);
        }
        pushMechanisms(in);

        // --- 5b: health
        boolean usable = accepted || haveOdo;
        double dox = 0;
        double doy = 0;
        double dth = 0;
        if (accepted && haveOdo) {
            dox = ox - lastOdoX;
            doy = oy - lastOdoY;
            dth = Angles.normalize(oh - lastOdoH);
        }
        ImuInputs imu = in.imu;
        if (imu != null && imu.connected && imu.fresh && finite(imu.yawRad)) {
            lastImuYaw = imu.yawRad;
        }
        boolean podFault = odo.status != null && odo.status.isPodFault();
        if (accepted) {
            lastAcceptedNs = nowNs;
        }
        if (!pinpointLost && everSeeded && (podFault || (!accepted && lastAcceptedNs != Long.MIN_VALUE
                && (nowNs - lastAcceptedNs) * 1e-9 > tun.pinpointLostS))) {
            pinpointLost = true;
            readySinceNs = Long.MIN_VALUE;
            lostBestX = bestX;
            lostBestY = bestY;
            lostBestH = bestH;
            lostImuYaw = lastImuYaw;
            if (sig != null) {
                sig.raise(LocSignals.EVT_PINPOINT_LOST);
            }
        }
        boolean pinpointBack = false;
        if (pinpointLost) {
            if (accepted) {
                if (readySinceNs == Long.MIN_VALUE) {
                    readySinceNs = nowNs;
                }
                if ((nowNs - readySinceNs) * 1e-9 >= tun.pinpointBackS) {
                    pinpointLost = false;
                    pinpointBack = true;
                }
            } else {
                readySinceNs = Long.MIN_VALUE;
            }
        }
        // the range layer's odometry for this loop
        range.beginLoop(ox, oy, oh);
        boolean resetJump = sig != null && sig.resetSeen;
        if (odo.resetCount != lastResetCount) {
            resetJump |= lastResetCount != Integer.MIN_VALUE;
            lastResetCount = odo.resetCount;
        }
        if (pinpointBack) {
            // re-seed: position held, the IMU's turn during the loss applied (6.2)
            double turn = finite(lostImuYaw) && finite(lastImuYaw) ? Angles.normalize(lastImuYaw - lostImuYaw) : 0.0;
            reseedAt(lostBestX, lostBestY, Angles.normalize(lostBestH + turn), tun.reseedPosM, tun.reseedPosM,
                    tun.reseedHeadRad);
            ownSuspect = true;
            relocalized = true;
            walls.clear();
            if (sig != null) {
                sig.raise(LocSignals.EVT_PINPOINT_BACK);
            }
            records[REC_FOLD].source = UpdateRecord.SOURCE_RESEED;
            dox = 0;
            doy = 0;
            dth = 0;
        } else if (resetJump && range.seeded() && accepted && prevBestValid) {
            // a confirmed Pinpoint reset: T absorbs the jump, the fused pose stays where it was (6.2)
            range.absorbOdometryJump(tPoseX, tPoseY, tPoseH);
            unc.inflate(RESET_INFLATE_POS_M, RESET_INFLATE_POS_M, RESET_INFLATE_HEAD_RAD);
            relocalized = true;
            dox = 0;
            doy = 0;
            dth = 0;
        }

        // the seed lands on the first accepted reading (the M1 rule)
        boolean seededNow = false;
        if (seedPending && accepted) {
            applySeed(nowNs);
            seededNow = true;
            relocalized = true;
            dox = 0;
            doy = 0;
            dth = 0;
        }

        // --- 5c: predict
        double ds = Math.sqrt(dox * dox + doy * doy);
        if (range.seeded() && accepted && !seededNow) {
            double rateScale = odo.deviceHz > 0 && (odo.deviceHz < tun.rateMinHz || odo.deviceHz > tun.rateMaxHz)
                    ? RATE_OUT_NOISE_K : 1.0;
            boolean imuMode = sig != null && sig.headingMode == PoseState.HeadingSource.IMU;
            unc.setNoiseScale(rateScale, imuMode ? tun.imuModeNoiseK : 1.0);
            double tiltFactor = sig == null ? 0.0 : sig.tiltState == TiltState.TILT_UNKNOWN ? 1.0
                    : sig.tiltState == TiltState.TILTED ? sig.tiltFactor : 0.0;
            boolean moving = ds > 0 || dth != 0;
            unc.predict(dox, doy, dth, moving ? dt : 0.0, tiltFactor, range.offsetHeadingRad(), range.bestH());
        } else if (range.seeded() && !accepted) {
            double sp = Math.sqrt(vx * vx + vy * vy) * dt;
            unc.inflate(sp, sp, 0.0);
        }

        // --- 5d: the IMU heading update (IMU mode only)
        if (sig != null && sig.headingMode == PoseState.HeadingSource.IMU && sig.imuHeadingFresh && range.seeded()
                && !pinpointLost) {
            UpdateRecord rec = records[REC_IMU];
            rec.source = UpdateRecord.SOURCE_IMU_HEADING;
            double z = Angles.normalize(sig.imuYawRad + sig.imuOffsetRad);
            openGate.set(Double.POSITIVE_INFINITY, RejectReason.NONE, Double.POSITIVE_INFINITY, RejectReason.NONE);
            if (range.update1(Angles.normalize(z - range.bestH()), 0.0, 0, 0, 1, tun.imuSigmaRad * tun.imuSigmaRad,
                    openGate, rec)) {
                opImuUpdates++;
            }
            rec.source = UpdateRecord.SOURCE_IMU_HEADING;
        }

        // --- 5e: the range layer: anchors (at most 1), then walls
        motion.vxMps = vx;
        motion.vyMps = vy;
        motion.omegaRadPerS = accepted && odo.omegaRadPerS == odo.omegaRadPerS ? odo.omegaRadPerS : 0.0;
        motion.tiltRad = sig != null ? sig.tiltRad : 0.0;
        motion.tilt = sig != null ? sig.tiltState : TiltState.LEVEL;
        if (range.seeded() && !pinpointLost && accepted) {
            DriveOutputs d = in.drive;
            double fwd = 0;
            double left = 0;
            if (d != null) {
                double fl = d.power(DriveOutputs.FL);
                double bl = d.power(DriveOutputs.BL);
                double fr = d.power(DriveOutputs.FR);
                double br = d.power(DriveOutputs.BR);
                fwd = 0.25 * (fl + bl + fr + br);
                left = 0.25 * (-fl + bl + fr - br);
            }
            Alliance al = in.match != null ? in.match.alliance : Alliance.RED;
            double speed = Math.sqrt(vx * vx + vy * vy);
            if (!range.blockedThisLoop() && anchors.process(nowNs, al, speed, motion.omegaRadPerS, fwd, left,
                    flowerDockWanted, range, records[REC_ANCHOR])) {
                opAnchorUpdates++;
                lastAnchorNs = nowNs;
            }
            if (in.walls != null) {
                opRangeUpdates = walls.process(in.walls, wallSensors, in.ehLost, nowNs, motion, odomHistory, range, unc,
                        wallRecords);
                for (int f = 0; f < WallSensorInputs.FACES; f++) {
                    if (wallRecords[f].accepted) {
                        lastWallNs[f] = nowNs;
                    }
                }
            }
        }

        // --- 5f: the estimator's odometry: T o odo in FTC inches at the Pinpoint's sample time
        if (range.seeded()) {
            tPoseX = range.bestX();
            tPoseY = range.bestY();
            tPoseH = range.bestH();
        }
        if (range.seeded() && accepted && !pinpointLost) {
            ftcPassedX = ftcX(tPoseX, tPoseY);
            ftcPassedY = ftcY(tPoseX, tPoseY);
            ftcPassedH = ftcHeading(tPoseH);
            est.addOdometry(ftcPassedX, ftcPassedY, ftcPassedH, odo.sampleNs);
            estFed = true;
        }
        // the fold check (G20): the loop after a fold, the estimator's offset must have dropped by the fold.
        // Request G40 (KINETIC-PLAN.md gap table): remove this inference when a pin exposes the absorbed correction.
        if (foldPending && estFed && accepted) {
            foldPending = false;
            double offX = est.x() - ftcPassedX;
            double offY = est.y() - ftcPassedY;
            double ex = offX - (offBeforeFoldX - foldFtcX);
            double ey = offY - (offBeforeFoldY - foldFtcY);
            double fold = Math.sqrt(foldFtcX * foldFtcX + foldFtcY * foldFtcY);
            if (Math.sqrt(ex * ex + ey * ey) > 0.5 * fold) {
                foldMissed++;
                if (sig != null) {
                    sig.raise(LocSignals.EVT_EST_FOLD_MISSED);
                }
            }
        }

        // --- 5g: tags (at most one addVision)
        double estOffX = 0;
        double estOffY = 0;
        double estOffH = 0;
        if (estFed && range.seeded()) {
            double offFx = est.x() - ftcPassedX;
            double offFy = est.y() - ftcPassedY;
            estOffX = INCH_M * offFy;
            estOffY = -INCH_M * offFx;
            estOffH = Angles.normalize(est.heading() - ftcPassedH);
        }
        tagCtx.estOffXM = estOffX;
        tagCtx.estOffYM = estOffY;
        tagCtx.estOffHRad = estOffH;
        tagCtx.seeded = range.seeded();
        tagCtx.seedSeq = seedSeq;
        tagCtx.lost = !range.seeded() || unc.sigmaPosMaxM() > tun.lostPosM;
        tagCtx.accelMps2 = Math.sqrt(ax * ax + ay * ay);
        tagCtx.running = in.match != null && in.match.phase == MatchInputs.Phase.RUNNING;
        if (!pinpointLost && accepted) {
            tags.process(in, vision, odomHistory, mechHistory, range, unc, est, tagCtx, tagOut,
                    records[REC_TAG]);
            if (tagOut.sent) {
                opVision++;
                if (tagOut.accepted) {
                    lastTagNs = tagOut.captureNs;
                    fixTagMask = tagOut.tagMask;
                    estRefusingSinceNs = Long.MIN_VALUE;
                    starvedRaised = false;
                } else if (estRefusingSinceNs == Long.MIN_VALUE) {
                    estRefusingSinceNs = nowNs;
                } else if (!starvedRaised && (nowNs - estRefusingSinceNs) * 1e-9 > tun.estStarvedS) {
                    starvedRaised = true;
                    if (sig != null) {
                        sig.raise(LocSignals.EVT_EST_STARVED);
                    }
                }
            }
            if (tagOut.firstLock) {
                range.seed(tagOut.lockXM, tagOut.lockYM, tagOut.lockHRad);
                tPoseX = range.bestX();
                tPoseY = range.bestY();
                tPoseH = range.bestH();
                if (!everSeeded) {
                    views.setDriverForward(tPoseH, oh);
                }
                everSeeded = true;
                ownSuspect = false;
                relocalized = true;
                lastTagNs = tagOut.captureNs;
                fixTagMask = tagOut.tagMask;
                // the estimator was reset to the lock pose: feed it this loop's pose
                ftcPassedX = ftcX(tPoseX, tPoseY);
                ftcPassedY = ftcY(tPoseX, tPoseY);
                ftcPassedH = ftcHeading(tPoseH);
                est.addOdometry(ftcPassedX, ftcPassedY, ftcPassedH, odo.sampleNs);
                estFed = true;
            }
        }

        // --- 5h: APPLY only: fold the estimator's correction into T
        if (est.correctedThisLoop() && foldSize(est.correctionX(), est.correctionY(), est.correctionHeading())
                >= FOLD_MIN_SIZE) {
            double cx = est.correctionX();
            double cy = est.correctionY();
            double ch = est.correctionHeading();
            offBeforeFoldX = est.x() - ftcPassedX;
            offBeforeFoldY = est.y() - ftcPassedY;
            foldFtcX = cx;
            foldFtcY = cy;
            foldPending = true;
            folds++;
            range.foldEstimatorCorrection(INCH_M * cy, -INCH_M * cx, ch);
            UpdateRecord rec = records[REC_FOLD];
            rec.source = UpdateRecord.SOURCE_FOLD;
            rec.accepted = true;
            rec.dxM = INCH_M * cy;
            rec.dyM = -INCH_M * cx;
            rec.dHRad = ch;
        }

        // --- 5i: PoseState
        if (range.seeded()) {
            if (estFed) {
                double offFx = est.x() - ftcPassedX;
                double offFy = est.y() - ftcPassedY;
                double offH = est.heading() - ftcPassedH;
                if (offFx == 0.0 && offFy == 0.0 && offH == 0.0) {
                    bestX = tPoseX;
                    bestY = tPoseY;
                    bestH = tPoseH;
                } else {
                    bestX = tPoseX + INCH_M * offFy;
                    bestY = tPoseY - INCH_M * offFx;
                    bestH = Angles.normalize(tPoseH + Angles.normalize(offH));
                }
            } else {
                bestX = tPoseX;
                bestY = tPoseY;
                bestH = tPoseH;
            }
        }
        // velocity (6.3): the odometry's own, turned into the field; corrections are never velocity
        double rvx = 0;
        double rvy = 0;
        if (accepted && finite(odo.vxMmPerS) && finite(odo.vyMmPerS)) {
            range.rotate(odo.vxMmPerS * 0.001, odo.vyMmPerS * 0.001, v2);
            rvx = v2[0];
            rvy = v2[1];
        }
        if (!velInit) {
            vx = rvx;
            vy = rvy;
            lastVx = vx;
            lastVy = vy;
            ax = 0;
            ay = 0;
            velInit = true;
        } else if (dt > 0) {
            double a = dt / (tun.velTauS + dt);
            vx += (rvx - vx) * a;
            vy += (rvy - vy) * a;
            double rax = (vx - lastVx) / dt;
            double ray = (vy - lastVy) / dt;
            double aa = dt / (tun.accTauS + dt);
            ax += (rax - ax) * aa;
            ay += (ray - ay) * aa;
            double am = Math.sqrt(ax * ax + ay * ay);
            if (am > tun.accClipMps2) {
                ax *= tun.accClipMps2 / am;
                ay *= tun.accClipMps2 / am;
            }
            lastVx = vx;
            lastVy = vy;
        }
        // correction total: the best pose against last loop's best carried by the odometry (motion is not a jump)
        double cdx = 0;
        double cdy = 0;
        double cdh = 0;
        if (range.seeded()) {
            if (prevBestValid && !seededNow) {
                double c = StrictMath.cos(range.offsetHeadingRad());
                double s = StrictMath.sin(range.offsetHeadingRad());
                cdx = bestX - (out.xM + c * dox - s * doy);
                cdy = bestY - (out.yM + s * dox + c * doy);
                cdh = Angles.normalize(bestH - (out.headingRad + dth));
                corrTotX += cdx;
                corrTotY += cdy;
                corrTotH += cdh;
                if (tagOut.accepted) {
                    tags.noteCorrection(cdx, cdy);           // the single-CELL creep guard (TagUpdate)
                }
            }
            prevBestValid = true;
        }
        fill(out, in, sig, odo, nowNs, relocalized);
        if (usable) {
            haveOdo = true;
        }
        if (accepted) {
            lastOdoX = ox;
            lastOdoY = oy;
            lastOdoH = oh;
        }

        // --- 5j: views
        PoseState.HeadingSource mode = sig != null ? sig.headingMode : PoseState.HeadingSource.PINPOINT;
        double driverSource = mode == PoseState.HeadingSource.IMU && finite(lastImuYaw) ? lastImuYaw : oh;
        if (mode != lastHeadingMode) {
            views.setDriverForward(views.driverHeadingRad(), driverSource); // no jump on the switch
            lastHeadingMode = mode;
        }
        if (range.seeded()) {
            views.update(bestX, bestY, bestH, ox, oy, oh, odo.vxMmPerS * 0.001, odo.vyMmPerS * 0.001, dt,
                    pedroFollowing, driverSource);
        }

        // --- 5k: the drift meter and the records
        drift.loop(nowNs, dt, ds, dth, cdx, cdy, cdh, corrTotX, corrTotY, out.fixAgeS, tun.fixMaxAgeS,
                out.positionSigmaM(), out.headingSigmaRad(), out.tiltState);
        if (sig != null && !sig.odomAccepted && sig.odomReason != null && sig.odomReason.isRefusal()) {
            lastReject = sig.odomReason; // the odometry is a source too (11.1: the last refusal of any source)
        }
        for (int i = 0; i < RECORDS; i++) {
            UpdateRecord r = records[i];
            r.loop = ctx != null ? ctx.loopIndex : 0L;
            if (r.source != UpdateRecord.SOURCE_NONE) {
                drift.record(r);
                if (r.reason != null && r.reason.isRefusal()) {
                    lastReject = r.reason;
                }
            }
        }
        out.lastReject = lastReject;
        // the NIS of this loop's last accepted update, and the mode-compare flags (M3 SIM handoff)
        out.lastUpdateD2 = Double.NaN;
        out.lastUpdateDof = 0;
        out.lastUpdateKind = "";
        for (int i = 0; i < RECORDS; i++) {
            UpdateRecord r = records[i];
            if (r.accepted && r.source != UpdateRecord.SOURCE_FOLD && r.source != UpdateRecord.SOURCE_RESEED
                    && r.d2 == r.d2) {
                out.lastUpdateD2 = r.d2;
                out.lastUpdateDof = r.dof;
                out.lastUpdateKind = KINDS[r.source];
            }
        }
        out.rangeUpdatedThisLoop = opRangeUpdates > 0 || opAnchorUpdates > 0;
        out.foldedThisLoop = records[REC_FOLD].source == UpdateRecord.SOURCE_FOLD && records[REC_FOLD].accepted;
        seededThisLoop = seededNow;
        if (tagOut.mode == TagSolver.Mode.FULL && !tagOut.demoted && tagOut.accepted) {
            drift.camYawResid(tags.camYawResidRad());
        }
    }

    private void fill(PoseState out, LocFrame in, LocSignals sig, OdometryInputs odo, long nowNs,
                      boolean relocalized) {
        out.sampleNs = odo.sampleNs;
        out.xM = bestX;
        out.yM = bestY;
        out.headingRad = bestH;
        out.vxMps = vx;
        out.vyMps = vy;
        out.omegaRadps = odo.omegaRadPerS == odo.omegaRadPerS && !pinpointLost ? odo.omegaRadPerS : 0.0;
        out.axMps2 = ax;
        out.ayMps2 = ay;
        unc.covariance(p9);
        out.setCovariance(p9);
        long refNs = odo.sampleNs;
        out.fixAgeS = lastTagNs == Long.MIN_VALUE ? Double.POSITIVE_INFINITY : Math.max(0.0, (refNs - lastTagNs) * 1e-9);
        out.wallFixAgeS[PoseState.FACE_FRONT] = age(nowNs, lastWallNs[WallSensorInputs.FRONT]);
        out.wallFixAgeS[PoseState.FACE_LEFT] = age(nowNs, lastWallNs[WallSensorInputs.LEFT]);
        out.wallFixAgeS[PoseState.FACE_REAR] = age(nowNs, lastWallNs[WallSensorInputs.REAR]);
        out.wallFixAgeS[PoseState.FACE_RIGHT] = age(nowNs, lastWallNs[WallSensorInputs.RIGHT]);
        out.anchorAgeS = age(nowNs, lastAnchorNs);
        out.headingSource = sig != null ? sig.headingMode : PoseState.HeadingSource.PINPOINT;
        out.headingSuspect = (sig != null && sig.headingSuspect) || ownSuspect;
        out.tiltState = sig != null ? sig.tiltState : TiltState.LEVEL;
        out.tiltRad = sig != null ? sig.tiltRad : 0.0;
        out.tiltRateRadPerS = sig != null ? sig.tiltRateRadPerS : 0.0;
        out.imuBurst = sig != null && sig.imuBurst;
        out.fixTagMask = fixTagMask;
        out.camYawResidRad = tags.camYawResidRad();
        out.correctionTotalXM = corrTotX;
        out.correctionTotalYM = corrTotY;
        out.correctionTotalHRad = corrTotH;
        out.relocalizedThisLoop = relocalized;
        out.updateTrust(pinpointLost || !range.seeded(), tun.lockedPosM, tun.lockedHeadRad, tun.fixWindowS,
                tun.lostPosM);
        if (sig != null) {
            out.setHold(sig.hold, sig.holdReason);
        }
    }

    private static double age(long nowNs, long thenNs) {
        return thenNs == Long.MIN_VALUE ? Double.POSITIVE_INFINITY : Math.max(0.0, (nowNs - thenNs) * 1e-9);
    }

    private void applySeed(long nowNs) {
        range.seed(pendingSeed.xM, pendingSeed.yM, pendingSeed.headingRad);
        unc.reset(pendingSeed.sigmaNormalM, pendingSeed.sigmaAlongM, pendingSeed.sigmaHeadingRad,
                pendingSeed.wallNormalRad);
        est.reset(ftcX(range.bestX(), range.bestY()), ftcY(range.bestX(), range.bestY()),
                ftcHeading(range.bestH()));
        estFed = false;
        foldPending = false;
        views.reset();
        views.setDriverForward(range.bestH(), range.odoH());
        walls.clear();
        anchors.clear();
        seedPending = false;
        everSeeded = true;
        seedSeq = pendingSeed.seq;
        ownSuspect = false;
        pinpointLost = false;
        corrTotX = 0;
        corrTotY = 0;
        corrTotH = 0;
        prevBestValid = false;
        drift.reset();
        tPoseX = range.bestX();
        tPoseY = range.bestY();
        tPoseH = range.bestH();
    }

    private void reseedAt(double x, double y, double h, double sxM, double syM, double sHRad) {
        range.seed(x, y, h);
        unc.resetDiagonal(sxM, syM, sHRad);
        est.reset(ftcX(x, y), ftcY(x, y), ftcHeading(h));
        estFed = false;
        foldPending = false;
        tPoseX = range.bestX();
        tPoseY = range.bestY();
        tPoseH = range.bestH();
    }

    private void pushMechanisms(LocFrame in) {
        TurretInputs t = in.turret;
        LiftInputs l = in.lift;
        if (t == null && l == null) {
            return;
        }
        long ns = t != null ? t.sampleNs : l.sampleNs;
        double turretRad = t != null ? t.rawCounts / QbConfig.Turret.COUNTS_PER_RAD + turretZeroRad : 0.0;
        double liftM = l != null ? (l.rawCounts - liftZeroCounts) / QbConfig.Lift.COUNTS_PER_M : 0.0;
        boolean tv = t != null && t.connected && in.turretZeroValid;
        boolean lv = l != null && l.connected && in.liftZeroKnown && !in.ehLost;
        mechHistory.push(ns, turretRad, liftM, tv, lv);
    }

    private static double foldSize(double cx, double cy, double ch) {
        return Math.sqrt(cx * cx + cy * cy) + FOLD_HEADING_WEIGHT * Math.abs(Angles.normalize(ch));
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    // ------------------------------------------------------------------------------------------------ tuning

    /**
     * The {@code QbTuning.Loc} values through the step-3 view: slots looked up once, read each loop (allocation-free).
     * Booleans and ints are read with {@link TuningView#getBoolean} and {@link TuningView#getInt}.
     */
    private final class Tuning {
        private final TuningView v;
        private final int[] slots = new int[N];
        double pinpointLostS = 0.5;
        double pinpointBackS = 0.2;
        double reseedPosM = 0.3;
        double reseedHeadRad = 5.0 * DEG;
        double rateMinHz = 900;
        double rateMaxHz = 2000;
        double imuModeNoiseK = 4.0;
        double imuSigmaRad = 0.5 * DEG;
        double velTauS = 0.03;
        double accTauS = 0.1;
        double accClipMps2 = 4.0;
        double lockedPosM = 0.050;
        double lockedHeadRad = 1.5 * DEG;
        double fixWindowS = 5.0;
        double lostPosM = 0.300;
        double estStarvedS = 5.0;
        /** The shot's recent-fix age (SHOT-PHYSICS 12.4; not a Loc tunable): coverage in the drift meter. */
        double fixMaxAgeS = 1.5;
        int hiveFrames = 3;
        double hiveConfirmS = 0.15;
        double hiveTipS = 2.1;
        // last pushed estimator values
        private int estMode = -1;
        private double estAge = Double.NaN;
        private double estJump = Double.NaN;
        private int estRecover = -1;
        private double estSpin = Double.NaN;
        private double estSpeed = Double.NaN;
        private double estRange = Double.NaN;
        private double estOdo = Double.NaN;
        private double estOdoRad = Double.NaN;

        Tuning(TuningView v) {
            this.v = v;
            for (int i = 0; i < N; i++) {
                slots[i] = v == null ? -1 : v.slotOf("Loc." + NAMES[i], ELEMENT[i]);
            }
        }

        private double d(int i, double dflt) {
            int s = slots[i];
            return s < 0 ? dflt : v.getDouble(s);
        }

        private boolean b(int i, boolean dflt) {
            int s = slots[i];
            return s < 0 ? dflt : v.getBoolean(s);
        }

        private int n(int i, int dflt) {
            int s = slots[i];
            return s < 0 ? dflt : v.getInt(s);
        }

        void refresh(boolean force) {
            // process noise and floors
            unc.setNoise(d(K_ALONG_SLOT, 0.015), d(K_CROSS_SLOT, 0.010), d(K_TURN_SLOT, 0.003), d(K_HEAD_DIST_SLOT, 0.001),
                    d(K_HEAD_TIME_SLOT, 0.0), d(K_TILT_HEADING_SLOT, 0.02));
            unc.setFloors(d(P_POS_FLOOR_MM_SLOT, 5.0) * 0.001, d(P_HEAD_FLOOR_DEG_SLOT, 0.05) * DEG);
            velTauS = d(VEL_TAU_S_SLOT, 0.03);
            accTauS = d(ACC_TAU_S_SLOT, 0.1);
            accClipMps2 = d(ACC_CLIP_MPS2_SLOT, 4.0);
            pinpointLostS = d(PINPOINT_LOST_S_SLOT, 0.5);
            pinpointBackS = d(PINPOINT_BACK_S_SLOT, 0.2);
            reseedPosM = d(RESEED_POS_SIGMA_M_SLOT, 0.3);
            reseedHeadRad = d(RESEED_HEAD_SIGMA_DEG_SLOT, 5.0) * DEG;
            rateMinHz = d(PINPOINT_RATE_MIN_HZ_SLOT, 900);
            rateMaxHz = d(PINPOINT_RATE_MAX_HZ_SLOT, 2000);
            imuModeNoiseK = d(IMU_MODE_HEADING_NOISE_K_SLOT, 4.0);
            imuSigmaRad = d(IMU_HEADING_SIGMA_DEG_SLOT, 0.5) * DEG;
            lockedPosM = d(TRUST_LOCKED_POS_MM_SLOT, 50) * 0.001;
            lockedHeadRad = d(TRUST_LOCKED_HEAD_DEG_SLOT, 1.5) * DEG;
            fixWindowS = d(TRUST_FIX_WINDOW_S_SLOT, 5.0);
            lostPosM = d(TRUST_LOST_POS_MM_SLOT, 300) * 0.001;
            estStarvedS = d(EST_STARVED_S_SLOT, 5.0);
            hiveFrames = n(HIVE_CONFIRM_FRAMES_SLOT, 3);
            hiveConfirmS = d(HIVE_CONFIRM_S_SLOT, 0.15);
            hiveTipS = d(HIVE_TIP_WINDOW_S_SLOT, 2.1);
            // tags
            TagUpdate.Params t = tagParams;
            t.enabled = b(TAGS_ENABLED_SLOT, true);
            t.maxAgeS = d(LL_MAX_AGE_MS_SLOT, 100) * 0.001;
            t.sigmaAngRad = d(SIGMA_ANG_DEG_SLOT, 0.1) * DEG;
            t.sigmaMapM = d(SIGMA_MAP_MM_SLOT, 5) * 0.001;
            t.sigmaTimeS = d(SIGMA_T_MS_SLOT, 5) * 0.001;
            t.exposureS = d(EXPOSURE_MS_SLOT, 4) * 0.001;
            t.sigmaPitchRad = d(SIGMA_PITCH_DEG_SLOT, 0.3) * DEG;
            t.pitchPerGRad = d(PITCH_PER_G_DEG_SLOT, 1.5) * DEG;
            t.posFloorM = d(TAG_POS_FLOOR_MM_SLOT, 15) * 0.001;
            t.headFloorRad = d(TAG_HEAD_FLOOR_DEG_SLOT, 0.5) * DEG;
            t.backlashRad = d(TURRET_BACKLASH_DEG_SLOT, 0.8) * DEG;
            t.fullBaselineM = d(FULL_BASELINE_M_SLOT, 0.2286);
            t.minTagPx = d(MIN_TAG_PX_SLOT, 15);
            t.maxRangeM = d(MAX_TAG_RANGE_M_SLOT, 3.0);
            t.maxResidRad = d(MAX_RESID_DEG_SLOT, 0.5) * DEG;
            t.maxCamYawRateRadPerS = d(MAX_CAM_YAW_RATE_DPS_SLOT, 90) * DEG;
            t.maxTurretRateRadPerS = d(MAX_TURRET_RATE_DPS_SLOT, 120) * DEG;
            t.reversalHoldS = d(REVERSAL_HOLD_S_SLOT, 0.1);
            t.maxSpeedMps = d(MAX_SPEED_MPS_SLOT, 1.2);
            t.pitchSolveOffK = d(PITCH_SOLVE_OFF_K_SLOT, 3.0);
            t.tiltMaxRad = d(TILT_TAG_MAX_DEG_SLOT, 3.0) * DEG;
            t.headingJumpEnabled = b(HEADING_JUMP_ENABLED_SLOT, false);
            t.headingJumpAutoRad = d(HEADING_JUMP_AUTO_DEG_SLOT, 4) * DEG;
            t.headingJumpTeleopRad = d(HEADING_JUMP_TELEOP_DEG_SLOT, 10) * DEG;
            t.preferGoalTags = b(PREFER_GOAL_TAGS_SLOT, false);
            t.d2GateEnabled = b(TAG_D2_GATE_ENABLED_SLOT, false);
            t.useOpponentHiveTags = b(USE_OPPONENT_HIVE_TAGS_SLOT, true);
            t.firstLockFrames = n(FIRSTLOCK_FRAMES_SLOT, 3);
            t.firstLockAgreeM = d(FIRSTLOCK_AGREE_M_SLOT, 0.10);
            t.firstLockAgreeRad = d(FIRSTLOCK_AGREE_DEG_SLOT, 6) * DEG;
            t.firstLockWindowS = d(FIRSTLOCK_WINDOW_S_SLOT, 0.5);
            t.aprilTagPipeline = n(LL_APRILTAG_PIPELINE_SLOT, 0);
            t.fullMaxHeadSigmaRad = d(TAG_FULL_MAX_HEAD_SIGMA_DEG_SLOT, 1.0) * DEG;
            t.hiveSingleCellMaxSigmaM = d(HIVE_SINGLE_CELL_SIGMA_MM_SLOT, 100) * 0.001;
            t.hiveFitShare = d(HIVE_FIT_SHARE_SLOT, 0.3);
            t.initFrames = n(INIT_REFINE_FRAMES_SLOT, 5);
            t.initAgreeM = d(INIT_AGREE_MM_SLOT, 20) * 0.001;
            t.initAgreeRad = d(INIT_AGREE_DEG_SLOT, 1.0) * DEG;
            t.initSeedM = d(INIT_SEED_MM_SLOT, 100) * 0.001;
            t.boundsMarginM = d(BOUNDS_MARGIN_MM_SLOT, 50) * 0.001;
            t.camResidTauS = d(CAM_RESID_TAU_S_SLOT, 5.0);
            t.creepLimitM = d(TAG_CREEP_MM_SLOT, 50) * 0.001;
            t.creepTauS = d(TAG_CREEP_TAU_S_SLOT, 1.0);
            t.xyHeadingStdRad = d(XY_MODE_HEADING_STD_RAD_SLOT, 10);
            vision.setTimeSource(n(LL_TIME_SOURCE_SLOT, 0) == 1 ? Vision.TIME_STALENESS : Vision.TIME_HUB_STAMP,
                    d(LL_TIME_TRIM_MS_SLOT, 0));
            // walls
            WallUpdate.Params w = wallParams;
            w.enabled = b(WALL_ENABLED_SLOT, true);
            w.biasM = d(WALL_BIAS_MM_SLOT, 1.1) * 0.001;
            for (int f = 0; f < 4; f++) {
                w.rCleanM[f] = d(R_CLEAN_MM_SLOT + f, f == 3 ? 280 : 180) * 0.001;
                w.minM[f] = d(WALL_MIN_MM_SLOT, 50) * 0.001;
                wallSensors.setCalibration(f, d(WALL_GAIN_SLOT + f, f == 0 ? 1.0 : 1000.0 / 3.3) * 0.001,
                        d(WALL_OFFSET_MM_SLOT + f, 0) * 0.001, w.minM[f], Double.POSITIVE_INFINITY);
            }
            wallSensors.setLatencyS(d(WALL_LATENCY_MS_SLOT, 30) * 0.001);
            w.squareRad = d(WALL_SQUARE_DEG_SLOT, 10) * DEG;
            w.tiltMaxRad = t.tiltMaxRad;
            w.gateM = d(WALL_GATE_MM_SLOT, 30) * 0.001;
            w.blockedM = d(WALL_BLOCKED_MM_SLOT, 60) * 0.001;
            w.readThroughM = d(WALL_READTHROUGH_MM_SLOT, 60) * 0.001;
            w.spotMarginM = d(WALL_SPOT_MARGIN_MM_SLOT, 30) * 0.001;
            w.flowerZoneHalfM = d(WALL_FLOWER_REJECT_MM_SLOT, 160) * 0.001;
            w.medianMin = n(WALL_MEDIAN_MIN_SLOT, 3);
            w.medianMax = n(WALL_MEDIAN_MAX_SLOT, 5);
            w.windowS = d(WALL_WINDOW_MS_SLOT, 150) * 0.001;
            w.windowFrontS = d(WALL_WINDOW_FRONT_MS_SLOT, 250) * 0.001;
            w.steadyM = d(WALL_STEADY_MM_SLOT, 20) * 0.001;
            w.maxNormalSpeedMps = d(WALL_MAX_NORMAL_SPEED_MPS_SLOT, 0.4);
            w.maxTurnRadPerS = d(WALL_MAX_TURN_DPS_SLOT, 60) * DEG;
            w.sigmaM = d(WALL_SIGMA_MM_SLOT, 6) * 0.001;
            w.stuckS = d(WALL_STUCK_S_SLOT, 0.5);
            w.stuckMoveM = d(WALL_STUCK_MOVE_MM_SLOT, 20) * 0.001;
            w.escapeEnabled = b(WALL_ESCAPE_ENABLED_SLOT, false);
            w.stillMoveM = d(STILL_MOVE_M_SLOT, 0.03);
            w.stillTurnRad = d(STILL_TURN_DEG_SLOT, 2) * DEG;
            // anchors
            ContactAnchors.Params a = anchorParams;
            a.enabled = b(ANCHORS_ENABLED_SLOT, true);
            a.flowerDockEnabled = b(FLOWER_DOCK_ENABLED_SLOT, false);
            a.stallS = d(ANCHOR_STALL_S_SLOT, 0.3);
            a.stallSpeedMps = d(ANCHOR_STALL_SPEED_MPS_SLOT, 0.05);
            a.pushMin = d(ANCHOR_PUSH_MIN_SLOT, 0.08);
            a.windowM = d(ANCHOR_WINDOW_M_SLOT, 0.1016);
            a.headingWindowRad = d(ANCHOR_HEADING_DEG_SLOT, 10) * DEG;
            a.headingFixMaxRad = d(ANCHOR_HEADING_FIX_MAX_DEG_SLOT, 2) * DEG;
            a.stillTurnRadPerS = d(ANCHOR_HEADING_STILL_DPS_SLOT, 2) * DEG;
            a.loadingMarginM = d(ANCHOR_LZ_MARGIN_M_SLOT, 0.0508);
            a.sigmaM = d(ANCHOR_SIGMA_MM_SLOT, 3) * 0.001;
            a.sigmaHeadingRad = d(ANCHOR_HEADING_SIGMA_DEG_SLOT, 1) * DEG;
            // views and drift
            views.setLimits(d(PEDRO_SLEW_MPS_SLOT, 0.0508), d(PEDRO_SLEW_DPS_SLOT, 5) * DEG, d(PEDRO_SNAP_M_SLOT, 0.15),
                    d(PEDRO_SNAP_DEG_SLOT, 5) * DEG);
            drift.setLimits(d(DRIFT_ON_MPS_SLOT, 0.025), d(DRIFT_OFF_MPS_SLOT, 0.015), d(DRIFT_STEP_M_SLOT, 0.05));
            // the estimator: push a changed EST_* value to its setters (never est.tunable(true))
            int mode = n(EST_MODE_SLOT, 0) == 1 ? KineticPoseEstimator.APPLY : KineticPoseEstimator.SHADOW;
            double age = d(EST_MAX_AGE_MS_SLOT, 100);
            double jump = d(EST_MAX_JUMP_IN_SLOT, 12);
            int recover = n(EST_RECOVER_FRAMES_SLOT, 3);
            double spin = d(EST_MAX_SPIN_DPS_SLOT, 90);
            double speed = d(EST_MAX_SPEED_IPS_SLOT, 47);
            double rangeFtc = t.maxRangeM / INCH_M;
            double odoStd = d(EST_ODO_STD_IN_SLOT, 0.59);
            double odoRad = d(EST_ODO_STD_RAD_SLOT, 0.003);
            if (force || mode != estMode || age != estAge || jump != estJump || recover != estRecover
                    || spin != estSpin || speed != estSpeed || rangeFtc != estRange || odoStd != estOdo
                    || odoRad != estOdoRad) {
                if (est != null) {
                    Vision.configure(est, mode, age, jump, recover, spin, speed, rangeFtc, odoStd, odoRad);
                }
                estMode = mode;
                estAge = age;
                estJump = jump;
                estRecover = recover;
                estSpin = spin;
                estSpeed = speed;
                estRange = rangeFtc;
                estOdo = odoStd;
                estOdoRad = odoRad;
            }
        }
    }

    // slot indices (array tunables take 4 consecutive indices)
    private static final String[] NAMES = {
            "K_ALONG", "K_CROSS", "K_TURN", "K_HEAD_DIST", "K_HEAD_TIME", "K_TILT_HEADING", "P_POS_FLOOR_MM",
            "P_HEAD_FLOOR_DEG", "VEL_TAU_S", "ACC_TAU_S", "ACC_CLIP_MPS2", "PINPOINT_LOST_S", "PINPOINT_BACK_S",
            "RESEED_POS_SIGMA_M", "RESEED_HEAD_SIGMA_DEG", "PINPOINT_RATE_MIN_HZ", "PINPOINT_RATE_MAX_HZ",
            "IMU_MODE_HEADING_NOISE_K", "IMU_HEADING_SIGMA_DEG", "TRUST_LOCKED_POS_MM", "TRUST_LOCKED_HEAD_DEG",
            "TRUST_FIX_WINDOW_S", "TRUST_LOST_POS_MM", "EST_STARVED_S", "TAGS_ENABLED", "LL_MAX_AGE_MS",
            "SIGMA_ANG_DEG", "SIGMA_MAP_MM", "SIGMA_T_MS", "EXPOSURE_MS", "SIGMA_PITCH_DEG", "PITCH_PER_G_DEG",
            "TAG_POS_FLOOR_MM", "TAG_HEAD_FLOOR_DEG", "TURRET_BACKLASH_DEG", "FULL_BASELINE_M", "MIN_TAG_PX",
            "MAX_TAG_RANGE_M", "MAX_RESID_DEG", "MAX_CAM_YAW_RATE_DPS", "MAX_TURRET_RATE_DPS", "REVERSAL_HOLD_S",
            "MAX_SPEED_MPS", "PITCH_SOLVE_OFF_K", "TILT_TAG_MAX_DEG", "HEADING_JUMP_ENABLED", "HEADING_JUMP_AUTO_DEG",
            "HEADING_JUMP_TELEOP_DEG", "PREFER_GOAL_TAGS", "TAG_D2_GATE_ENABLED", "USE_OPPONENT_HIVE_TAGS",
            "FIRSTLOCK_FRAMES", "FIRSTLOCK_AGREE_M", "FIRSTLOCK_AGREE_DEG", "XY_MODE_HEADING_STD_RAD",
            "LL_TIME_SOURCE", "LL_TIME_TRIM_MS", "WALL_ENABLED", "WALL_BIAS_MM",
            "R_CLEAN_MM", "R_CLEAN_MM", "R_CLEAN_MM", "R_CLEAN_MM", "WALL_MIN_MM",
            "WALL_GAIN", "WALL_GAIN", "WALL_GAIN", "WALL_GAIN",
            "WALL_OFFSET_MM", "WALL_OFFSET_MM", "WALL_OFFSET_MM", "WALL_OFFSET_MM",
            "WALL_LATENCY_MS", "WALL_SQUARE_DEG", "WALL_GATE_MM", "WALL_BLOCKED_MM", "WALL_READTHROUGH_MM",
            "WALL_SPOT_MARGIN_MM", "WALL_FLOWER_REJECT_MM", "WALL_MEDIAN_MIN", "WALL_MEDIAN_MAX", "WALL_WINDOW_MS",
            "WALL_WINDOW_FRONT_MS", "WALL_STEADY_MM", "WALL_MAX_NORMAL_SPEED_MPS", "WALL_MAX_TURN_DPS",
            "WALL_SIGMA_MM", "WALL_STUCK_S", "WALL_STUCK_MOVE_MM", "WALL_ESCAPE_ENABLED", "STILL_MOVE_M",
            "STILL_TURN_DEG", "ANCHORS_ENABLED", "FLOWER_DOCK_ENABLED", "ANCHOR_STALL_S", "ANCHOR_STALL_SPEED_MPS",
            "ANCHOR_PUSH_MIN", "ANCHOR_WINDOW_M", "ANCHOR_HEADING_DEG", "ANCHOR_HEADING_FIX_MAX_DEG",
            "ANCHOR_HEADING_STILL_DPS", "ANCHOR_LZ_MARGIN_M", "ANCHOR_SIGMA_MM", "ANCHOR_HEADING_SIGMA_DEG",
            "PEDRO_SLEW_MPS", "PEDRO_SLEW_DPS", "PEDRO_SNAP_M", "PEDRO_SNAP_DEG", "DRIFT_ON_MPS", "DRIFT_OFF_MPS",
            "DRIFT_STEP_M", "EST_MODE", "EST_MAX_AGE_MS", "EST_MAX_JUMP_IN", "EST_RECOVER_FRAMES",
            "EST_MAX_SPIN_DPS", "EST_MAX_SPEED_IPS", "EST_ODO_STD_IN", "EST_ODO_STD_RAD", "HIVE_CONFIRM_FRAMES",
            "HIVE_CONFIRM_S", "HIVE_TIP_WINDOW_S", "FIRSTLOCK_WINDOW_S", "LL_APRILTAG_PIPELINE",
            "TAG_FULL_MAX_HEAD_SIGMA_DEG", "HIVE_SINGLE_CELL_SIGMA_MM", "HIVE_FIT_SHARE", "INIT_REFINE_FRAMES",
            "INIT_AGREE_MM", "INIT_AGREE_DEG", "INIT_SEED_MM", "BOUNDS_MARGIN_MM", "CAM_RESID_TAU_S",
            "TAG_CREEP_MM", "TAG_CREEP_TAU_S"};
    private static final int N = NAMES.length;
    private static final int[] ELEMENT = new int[N];

    static {
        for (int i = 1; i < N; i++) {
            ELEMENT[i] = NAMES[i].equals(NAMES[i - 1]) ? ELEMENT[i - 1] + 1 : 0;
        }
    }

    private static int idx(String name) {
        for (int i = 0; i < N; i++) {
            if (NAMES[i].equals(name)) {
                return i;
            }
        }
        throw new IllegalStateException("no tunable slot " + name);
    }

    private static final int K_ALONG_SLOT = idx("K_ALONG");
    private static final int K_CROSS_SLOT = idx("K_CROSS");
    private static final int K_TURN_SLOT = idx("K_TURN");
    private static final int K_HEAD_DIST_SLOT = idx("K_HEAD_DIST");
    private static final int K_HEAD_TIME_SLOT = idx("K_HEAD_TIME");
    private static final int K_TILT_HEADING_SLOT = idx("K_TILT_HEADING");
    private static final int P_POS_FLOOR_MM_SLOT = idx("P_POS_FLOOR_MM");
    private static final int P_HEAD_FLOOR_DEG_SLOT = idx("P_HEAD_FLOOR_DEG");
    private static final int VEL_TAU_S_SLOT = idx("VEL_TAU_S");
    private static final int ACC_TAU_S_SLOT = idx("ACC_TAU_S");
    private static final int ACC_CLIP_MPS2_SLOT = idx("ACC_CLIP_MPS2");
    private static final int PINPOINT_LOST_S_SLOT = idx("PINPOINT_LOST_S");
    private static final int PINPOINT_BACK_S_SLOT = idx("PINPOINT_BACK_S");
    private static final int RESEED_POS_SIGMA_M_SLOT = idx("RESEED_POS_SIGMA_M");
    private static final int RESEED_HEAD_SIGMA_DEG_SLOT = idx("RESEED_HEAD_SIGMA_DEG");
    private static final int PINPOINT_RATE_MIN_HZ_SLOT = idx("PINPOINT_RATE_MIN_HZ");
    private static final int PINPOINT_RATE_MAX_HZ_SLOT = idx("PINPOINT_RATE_MAX_HZ");
    private static final int IMU_MODE_HEADING_NOISE_K_SLOT = idx("IMU_MODE_HEADING_NOISE_K");
    private static final int IMU_HEADING_SIGMA_DEG_SLOT = idx("IMU_HEADING_SIGMA_DEG");
    private static final int TRUST_LOCKED_POS_MM_SLOT = idx("TRUST_LOCKED_POS_MM");
    private static final int TRUST_LOCKED_HEAD_DEG_SLOT = idx("TRUST_LOCKED_HEAD_DEG");
    private static final int TRUST_FIX_WINDOW_S_SLOT = idx("TRUST_FIX_WINDOW_S");
    private static final int TRUST_LOST_POS_MM_SLOT = idx("TRUST_LOST_POS_MM");
    private static final int EST_STARVED_S_SLOT = idx("EST_STARVED_S");
    private static final int TAGS_ENABLED_SLOT = idx("TAGS_ENABLED");
    private static final int LL_MAX_AGE_MS_SLOT = idx("LL_MAX_AGE_MS");
    private static final int SIGMA_ANG_DEG_SLOT = idx("SIGMA_ANG_DEG");
    private static final int SIGMA_MAP_MM_SLOT = idx("SIGMA_MAP_MM");
    private static final int SIGMA_T_MS_SLOT = idx("SIGMA_T_MS");
    private static final int EXPOSURE_MS_SLOT = idx("EXPOSURE_MS");
    private static final int SIGMA_PITCH_DEG_SLOT = idx("SIGMA_PITCH_DEG");
    private static final int PITCH_PER_G_DEG_SLOT = idx("PITCH_PER_G_DEG");
    private static final int TAG_POS_FLOOR_MM_SLOT = idx("TAG_POS_FLOOR_MM");
    private static final int TAG_HEAD_FLOOR_DEG_SLOT = idx("TAG_HEAD_FLOOR_DEG");
    private static final int TURRET_BACKLASH_DEG_SLOT = idx("TURRET_BACKLASH_DEG");
    private static final int FULL_BASELINE_M_SLOT = idx("FULL_BASELINE_M");
    private static final int MIN_TAG_PX_SLOT = idx("MIN_TAG_PX");
    private static final int MAX_TAG_RANGE_M_SLOT = idx("MAX_TAG_RANGE_M");
    private static final int MAX_RESID_DEG_SLOT = idx("MAX_RESID_DEG");
    private static final int MAX_CAM_YAW_RATE_DPS_SLOT = idx("MAX_CAM_YAW_RATE_DPS");
    private static final int MAX_TURRET_RATE_DPS_SLOT = idx("MAX_TURRET_RATE_DPS");
    private static final int REVERSAL_HOLD_S_SLOT = idx("REVERSAL_HOLD_S");
    private static final int MAX_SPEED_MPS_SLOT = idx("MAX_SPEED_MPS");
    private static final int PITCH_SOLVE_OFF_K_SLOT = idx("PITCH_SOLVE_OFF_K");
    private static final int TILT_TAG_MAX_DEG_SLOT = idx("TILT_TAG_MAX_DEG");
    private static final int HEADING_JUMP_ENABLED_SLOT = idx("HEADING_JUMP_ENABLED");
    private static final int HEADING_JUMP_AUTO_DEG_SLOT = idx("HEADING_JUMP_AUTO_DEG");
    private static final int HEADING_JUMP_TELEOP_DEG_SLOT = idx("HEADING_JUMP_TELEOP_DEG");
    private static final int PREFER_GOAL_TAGS_SLOT = idx("PREFER_GOAL_TAGS");
    private static final int TAG_D2_GATE_ENABLED_SLOT = idx("TAG_D2_GATE_ENABLED");
    private static final int USE_OPPONENT_HIVE_TAGS_SLOT = idx("USE_OPPONENT_HIVE_TAGS");
    private static final int FIRSTLOCK_FRAMES_SLOT = idx("FIRSTLOCK_FRAMES");
    private static final int FIRSTLOCK_AGREE_M_SLOT = idx("FIRSTLOCK_AGREE_M");
    private static final int FIRSTLOCK_AGREE_DEG_SLOT = idx("FIRSTLOCK_AGREE_DEG");
    private static final int FIRSTLOCK_WINDOW_S_SLOT = idx("FIRSTLOCK_WINDOW_S");
    private static final int LL_APRILTAG_PIPELINE_SLOT = idx("LL_APRILTAG_PIPELINE");
    private static final int TAG_FULL_MAX_HEAD_SIGMA_DEG_SLOT = idx("TAG_FULL_MAX_HEAD_SIGMA_DEG");
    private static final int HIVE_SINGLE_CELL_SIGMA_MM_SLOT = idx("HIVE_SINGLE_CELL_SIGMA_MM");
    private static final int HIVE_FIT_SHARE_SLOT = idx("HIVE_FIT_SHARE");
    private static final int INIT_REFINE_FRAMES_SLOT = idx("INIT_REFINE_FRAMES");
    private static final int INIT_AGREE_MM_SLOT = idx("INIT_AGREE_MM");
    private static final int INIT_AGREE_DEG_SLOT = idx("INIT_AGREE_DEG");
    private static final int INIT_SEED_MM_SLOT = idx("INIT_SEED_MM");
    private static final int BOUNDS_MARGIN_MM_SLOT = idx("BOUNDS_MARGIN_MM");
    private static final int CAM_RESID_TAU_S_SLOT = idx("CAM_RESID_TAU_S");
    private static final int TAG_CREEP_MM_SLOT = idx("TAG_CREEP_MM");
    private static final int TAG_CREEP_TAU_S_SLOT = idx("TAG_CREEP_TAU_S");
    private static final int XY_MODE_HEADING_STD_RAD_SLOT = idx("XY_MODE_HEADING_STD_RAD");
    private static final int LL_TIME_SOURCE_SLOT = idx("LL_TIME_SOURCE");
    private static final int LL_TIME_TRIM_MS_SLOT = idx("LL_TIME_TRIM_MS");
    private static final int WALL_ENABLED_SLOT = idx("WALL_ENABLED");
    private static final int WALL_BIAS_MM_SLOT = idx("WALL_BIAS_MM");
    private static final int R_CLEAN_MM_SLOT = idx("R_CLEAN_MM");
    private static final int WALL_MIN_MM_SLOT = idx("WALL_MIN_MM");
    private static final int WALL_GAIN_SLOT = idx("WALL_GAIN");
    private static final int WALL_OFFSET_MM_SLOT = idx("WALL_OFFSET_MM");
    private static final int WALL_LATENCY_MS_SLOT = idx("WALL_LATENCY_MS");
    private static final int WALL_SQUARE_DEG_SLOT = idx("WALL_SQUARE_DEG");
    private static final int WALL_GATE_MM_SLOT = idx("WALL_GATE_MM");
    private static final int WALL_BLOCKED_MM_SLOT = idx("WALL_BLOCKED_MM");
    private static final int WALL_READTHROUGH_MM_SLOT = idx("WALL_READTHROUGH_MM");
    private static final int WALL_SPOT_MARGIN_MM_SLOT = idx("WALL_SPOT_MARGIN_MM");
    private static final int WALL_FLOWER_REJECT_MM_SLOT = idx("WALL_FLOWER_REJECT_MM");
    private static final int WALL_MEDIAN_MIN_SLOT = idx("WALL_MEDIAN_MIN");
    private static final int WALL_MEDIAN_MAX_SLOT = idx("WALL_MEDIAN_MAX");
    private static final int WALL_WINDOW_MS_SLOT = idx("WALL_WINDOW_MS");
    private static final int WALL_WINDOW_FRONT_MS_SLOT = idx("WALL_WINDOW_FRONT_MS");
    private static final int WALL_STEADY_MM_SLOT = idx("WALL_STEADY_MM");
    private static final int WALL_MAX_NORMAL_SPEED_MPS_SLOT = idx("WALL_MAX_NORMAL_SPEED_MPS");
    private static final int WALL_MAX_TURN_DPS_SLOT = idx("WALL_MAX_TURN_DPS");
    private static final int WALL_SIGMA_MM_SLOT = idx("WALL_SIGMA_MM");
    private static final int WALL_STUCK_S_SLOT = idx("WALL_STUCK_S");
    private static final int WALL_STUCK_MOVE_MM_SLOT = idx("WALL_STUCK_MOVE_MM");
    private static final int WALL_ESCAPE_ENABLED_SLOT = idx("WALL_ESCAPE_ENABLED");
    private static final int STILL_MOVE_M_SLOT = idx("STILL_MOVE_M");
    private static final int STILL_TURN_DEG_SLOT = idx("STILL_TURN_DEG");
    private static final int ANCHORS_ENABLED_SLOT = idx("ANCHORS_ENABLED");
    private static final int FLOWER_DOCK_ENABLED_SLOT = idx("FLOWER_DOCK_ENABLED");
    private static final int ANCHOR_STALL_S_SLOT = idx("ANCHOR_STALL_S");
    private static final int ANCHOR_STALL_SPEED_MPS_SLOT = idx("ANCHOR_STALL_SPEED_MPS");
    private static final int ANCHOR_PUSH_MIN_SLOT = idx("ANCHOR_PUSH_MIN");
    private static final int ANCHOR_WINDOW_M_SLOT = idx("ANCHOR_WINDOW_M");
    private static final int ANCHOR_HEADING_DEG_SLOT = idx("ANCHOR_HEADING_DEG");
    private static final int ANCHOR_HEADING_FIX_MAX_DEG_SLOT = idx("ANCHOR_HEADING_FIX_MAX_DEG");
    private static final int ANCHOR_HEADING_STILL_DPS_SLOT = idx("ANCHOR_HEADING_STILL_DPS");
    private static final int ANCHOR_LZ_MARGIN_M_SLOT = idx("ANCHOR_LZ_MARGIN_M");
    private static final int ANCHOR_SIGMA_MM_SLOT = idx("ANCHOR_SIGMA_MM");
    private static final int ANCHOR_HEADING_SIGMA_DEG_SLOT = idx("ANCHOR_HEADING_SIGMA_DEG");
    private static final int PEDRO_SLEW_MPS_SLOT = idx("PEDRO_SLEW_MPS");
    private static final int PEDRO_SLEW_DPS_SLOT = idx("PEDRO_SLEW_DPS");
    private static final int PEDRO_SNAP_M_SLOT = idx("PEDRO_SNAP_M");
    private static final int PEDRO_SNAP_DEG_SLOT = idx("PEDRO_SNAP_DEG");
    private static final int DRIFT_ON_MPS_SLOT = idx("DRIFT_ON_MPS");
    private static final int DRIFT_OFF_MPS_SLOT = idx("DRIFT_OFF_MPS");
    private static final int DRIFT_STEP_M_SLOT = idx("DRIFT_STEP_M");
    private static final int EST_MODE_SLOT = idx("EST_MODE");
    private static final int EST_MAX_AGE_MS_SLOT = idx("EST_MAX_AGE_MS");
    private static final int EST_MAX_JUMP_IN_SLOT = idx("EST_MAX_JUMP_IN");
    private static final int EST_RECOVER_FRAMES_SLOT = idx("EST_RECOVER_FRAMES");
    private static final int EST_MAX_SPIN_DPS_SLOT = idx("EST_MAX_SPIN_DPS");
    private static final int EST_MAX_SPEED_IPS_SLOT = idx("EST_MAX_SPEED_IPS");
    private static final int EST_ODO_STD_IN_SLOT = idx("EST_ODO_STD_IN");
    private static final int EST_ODO_STD_RAD_SLOT = idx("EST_ODO_STD_RAD");
    private static final int HIVE_CONFIRM_FRAMES_SLOT = idx("HIVE_CONFIRM_FRAMES");
    private static final int HIVE_CONFIRM_S_SLOT = idx("HIVE_CONFIRM_S");
    private static final int HIVE_TIP_WINDOW_S_SLOT = idx("HIVE_TIP_WINDOW_S");
}
