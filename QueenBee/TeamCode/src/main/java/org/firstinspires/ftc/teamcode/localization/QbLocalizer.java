package org.firstinspires.ftc.teamcode.localization;

import java.util.Arrays;
import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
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
 * The localizer. It owns the correction offset {@code T} ({@link RangeLayer}) and the pinned
 * {@link KineticPoseEstimator}; {@link #update} runs one loop's steps in a fixed order.
 * <p>
 * With every source off, the best pose equals {@code OdometryOnlyPose} bit for bit: the same arithmetic in the same order,
 * and an estimator offset of exactly 0. The estimator speaks FTC-frame inches.
 */
public final class QbLocalizer {
    private static final double DEG = Math.PI / 180.0;
    /** Meters per inch. */
    public static final double INCH_M = 0.0254;

    // Process noise and floors
    /** Along-track and cross-track position random walk. */
    private static final double K_ALONG = 0.015;
    private static final double K_CROSS = 0.01;
    /** Heading growth per angle turned, per distance, and per second while moving. */
    private static final double K_TURN = 0.003;
    private static final double K_HEAD_DIST = 0.001;
    private static final double K_HEAD_TIME = 0.0; // MEASURE
    /** Heading noise per meter while tilted. */
    private static final double K_TILT_HEADING = 0.02;
    private static final double P_POS_FLOOR_M = 0.005;
    private static final double P_HEAD_FLOOR_RAD = 0.05 * DEG;
    /** The process-noise factor while the Pinpoint's rate is outside its band, and on the heading in IMU mode. */
    private static final double RATE_OUT_NOISE_K = 4.0;
    private static final double RATE_MIN_HZ = 900;
    private static final double RATE_MAX_HZ = 2000;
    private static final double IMU_MODE_NOISE_K = 4.0;
    private static final double IMU_SIGMA_RAD = 0.5 * DEG;
    /** The covariance a confirmed Pinpoint reset adds. */
    private static final double RESET_INFLATE_POS_M = 0.050;
    private static final double RESET_INFLATE_HEAD_RAD = 3.0 * DEG;

    /** An INIT gyro zero that steps the odometry over this undid a real move; under it, only drift. */
    private static final double ZERO_STEP_M = 0.010;
    private static final double ZERO_STEP_RAD = 1.0 * DEG;

    // Pinpoint loss
    /** No accepted reading for this long is PINPOINT_LOST; accepted readings for this long bring it back. */
    private static final double PINPOINT_LOST_S = 0.5;
    private static final double PINPOINT_BACK_S = 0.2;
    private static final double RESEED_POS_M = 0.3;
    private static final double RESEED_HEAD_RAD = 5.0 * DEG;

    // Trust limits
    private static final double LOCKED_POS_M = 0.050;
    /**
     * Three of these still put a ball through the CELL opening from the farthest shot, 1.83 m and 30 degrees off square
     * (NECTAR: 0.174 m each way) and use all of it: this is no margin, P(make) is the real guard. Over the 1.5 degrees of
     * a start against the wall, which no tag lowers at that range. 1.83 m is only PlanField.SHOT_MAX_M.
     */
    private static final double LOCKED_HEAD_RAD = 1.8 * DEG;
    private static final double FIX_WINDOW_S = 5.0;
    private static final double LOST_POS_M = 0.300;

    // The pinned estimator's gates, in its own units
    static final double EST_MAX_JUMP_INCHES = 12.0;
    /** Refused agreeing frames before the next one is accepted. */
    static final int EST_RECOVER_FRAMES = 3;
    static final double EST_MAX_AGE_MS = 100.0;
    static final double EST_MAX_SPIN_DPS = 90.0;
    static final double EST_MAX_SPEED_IPS = 47.0;
    /** Odometry std devs the estimator uses (position at a 1 m move). */
    static final double EST_ODO_STD_INCHES = 0.59;
    static final double EST_ODO_STD_RAD = 0.003;
    /** Every sent frame refused for this long raises EST_STARVED. */
    private static final double EST_STARVED_S = 5.0;
    /**
     * The smallest correction folded into T (inches, plus the heading weighted per radian): twice the estimator's floor
     * for noticing an applied correction. A smaller one stays in the estimator's offset, which the best pose includes.
     */
    static final double FOLD_MIN_SIZE = 0.004;
    static final double FOLD_HEADING_WEIGHT = 10.0;

    // Sensors
    /** Added to every capture time. */
    private static final double LL_TIME_TRIM_MS = 0.0; // MEASURE
    /** Range offset per face. */
    private static final double[] WALL_OFFSET_MM = {0.0, 0.0, 0.0, 0.0}; // MEASURE
    /** Subtracted from the wall sensors' read stamp. */
    private static final double WALL_LATENCY_S = 0.030; // MEASURE
    /** Default wall gains: mm per mm on the front sensor, mm per volt on the analog ones. */
    private static final double FRONT_GAIN_MM = 1.0;
    private static final double ANALOG_GAIN_MM = 1000.0 / 3.3;

    // Pedro's view: the fastest it follows a correction, and the error that snaps it between paths
    private static final double PEDRO_SLEW_MPS = 0.0508;
    private static final double PEDRO_SLEW_RAD_PER_S = 5.0 * DEG;
    private static final double PEDRO_SNAP_M = 0.15;
    private static final double PEDRO_SNAP_RAD = 5.0 * DEG;

    private static final int HIVE_FRAMES = 3;
    private static final double HIVE_CONFIRM_S = 0.15;
    private static final double HIVE_TIP_S = 2.1; // VERIFY

    /** The record slots of one loop; the walls take four, in {@code WallSensorInputs} order. */
    public static final int REC_ANCHOR = 0;
    public static final int REC_WALL = 1;
    public static final int REC_IMU = 5;
    public static final int REC_TAG = 6;
    public static final int REC_FOLD = 7;
    public static final int RECORDS = 8;

    /** {@link PoseState#lastUpdateKind} per {@code UpdateRecord.SOURCE_*}. */
    private static final String[] KINDS = {"", "TAG", "WALL", "ANCHOR", "IMU_HEADING", "FOLD", "RESEED"};
    private static final long NEVER = Long.MIN_VALUE;

    private final Kalman3 k3 = new Kalman3();
    private final PoseUncertainty unc = new PoseUncertainty(k3);
    private final RangeLayer range = new RangeLayer(unc, k3);
    private final OdomHistory odomHistory = new OdomHistory();
    private final MechanismHistory mechHistory = new MechanismHistory();
    final TagUpdate.Params tagParams = new TagUpdate.Params();
    private final TagUpdate tags = new TagUpdate(tagParams, CameraChain.fromConfig());
    private final TagUpdate.Context tagCtx = new TagUpdate.Context();
    private final TagUpdate.Out tagOut = new TagUpdate.Out();
    private final Vision vision = new Vision();
    final WallUpdate.Params wallParams = new WallUpdate.Params();
    private final WallUpdate walls = new WallUpdate(wallParams);
    private final WallUpdate.Motion motion = new WallUpdate.Motion();
    private final WallSensors wallSensors = new WallSensors();
    final ContactAnchors.Params anchorParams = new ContactAnchors.Params();
    private final ContactAnchors anchors = new ContactAnchors(anchorParams);
    private final PoseViews views = new PoseViews();
    private final KineticPoseEstimator est;
    private final UpdateRecord[] records = new UpdateRecord[RECORDS];
    private final UpdateRecord[] wallRecords = new UpdateRecord[WallSensorInputs.FACES];
    private final RangeLayer.Gate openGate = new RangeLayer.Gate();
    private final double[] p9 = new double[9];
    private final double[] v2 = new double[2];
    private final long[] reasonCounts = new long[RejectReason.values().length];

    private final TuningView view;
    private final int slotSigmaAng;
    private final int slotMaxRange;
    private final int[] slotGain = new int[WallSensorInputs.FACES];
    private double pushedRangeM = Double.NaN;
    private int estimatorMode = KineticPoseEstimator.SHADOW;
    private double estMaxJumpInches = EST_MAX_JUMP_INCHES;

    private final PoseSeed pendingSeed = new PoseSeed();
    private boolean seedPending;
    /** The IMU yaw when a seed began to wait for an accepted reading, else NaN. */
    private double seedWaitImuYaw = Double.NaN;
    /** The heading and the IMU yaw when the last seed was applied (yaw NaN: no IMU then). */
    private double seedH;
    private double seedImuYaw = Double.NaN;
    private int seedSeq;
    private boolean everSeeded;

    // this loop's odometry (odometry frame): the accepted reading or the held one, and its change since the last one
    private long nowNs;
    private double dt;
    private boolean accepted;
    private double ox;
    private double oy;
    private double oh;
    private double dox;
    private double doy;
    private double dth;
    private boolean seededNow;
    private boolean relocalized;

    private boolean haveOdo;
    private double lastOdoX;
    private double lastOdoY;
    private double lastOdoH;
    private long lastAcceptedNs = NEVER;
    private int lastResetCount = Integer.MIN_VALUE;
    /** A reset is waiting for the first accepted reading in the new odometry frame. */
    private boolean resetPending;

    private boolean pinpointLost;
    private long readySinceNs = NEVER;
    private double lostBestX;
    private double lostBestY;
    private double lostBestH;
    private double lostDriverH;
    private double lostImuYaw = Double.NaN;
    private double lastImuYaw = Double.NaN;
    /** The heading is in doubt after a Pinpoint loss. */
    private boolean ownSuspect;
    /** The Pinpoint and the IMU disagreed, and no tag fit with its own heading has settled it since. */
    private boolean headingUnconfirmed;

    /** The best pose, {@code T o odo}, and the latter as passed to the estimator (FTC frame, inches). */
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
    private final FieldVelocity vel = new FieldVelocity();

    private boolean foldPending;
    private double foldFtcX;
    private double foldFtcY;
    private double offBeforeFoldX;
    private double offBeforeFoldY;
    private long estRefusingSinceNs = NEVER;
    private boolean starvedRaised;

    private long lastTagNs = NEVER;
    private final long[] lastWallNs = {NEVER, NEVER, NEVER, NEVER};
    private long lastAnchorNs = NEVER;
    private int fixTagMask;
    private RejectReason lastReject = RejectReason.NONE;
    private double corrTotX;
    private double corrTotY;
    private double corrTotH;
    private boolean prevBestValid;
    private PoseState.HeadingSource lastHeadingMode = PoseState.HeadingSource.PINPOINT;

    private double turretZeroRad;
    private long liftZeroCounts;
    private boolean pedroFollowing;

    // operation counts of the last loop
    private int opRangeUpdates;
    private int opAnchorUpdates;
    private int opImuUpdates;
    private int opVision;

    /** Reads its live values through {@code view} (null: the defaults). */
    public QbLocalizer(TuningView view) {
        this.view = view;
        slotSigmaAng = slot("Loc.SIGMA_ANG_DEG", 0);
        slotMaxRange = slot("Loc.MAX_TAG_RANGE_M", 0);
        for (int i = 0; i < RECORDS; i++) {
            records[i] = new UpdateRecord();
        }
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            slotGain[f] = slot("Loc.WALL_GAIN", f);
            wallRecords[f] = records[REC_WALL + f];
        }
        est = Vision.newEstimator(FieldFrames.HALF_M / INCH_M, TagMap.ID_MIN, TagMap.COUNT);
        unc.setNoise(K_ALONG, K_CROSS, K_TURN, K_HEAD_DIST, K_HEAD_TIME, K_TILT_HEADING);
        unc.setFloors(P_POS_FLOOR_M, P_HEAD_FLOOR_RAD);
        vision.setTimeSource(Vision.TIME_HUB_STAMP, LL_TIME_TRIM_MS);
        wallSensors.setLatencyS(WALL_LATENCY_S);
        views.setLimits(PEDRO_SLEW_MPS, PEDRO_SLEW_RAD_PER_S, PEDRO_SNAP_M, PEDRO_SNAP_RAD);
        refreshTuning();
    }

    private int slot(String name, int index) {
        return view == null ? -1 : view.slotOf(name, index);
    }

    private void refreshTuning() {
        if (slotSigmaAng >= 0) {
            tagParams.sigmaAngRad = view.getDouble(slotSigmaAng) * DEG;
        }
        if (slotMaxRange >= 0) {
            tagParams.maxRangeM = view.getDouble(slotMaxRange);
        }
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            double gainMm = slotGain[f] >= 0 ? view.getDouble(slotGain[f])
                    : f == WallSensorInputs.FRONT ? FRONT_GAIN_MM : ANALOG_GAIN_MM;
            wallSensors.setCalibration(f, gainMm * 0.001, WALL_OFFSET_MM[f] * 0.001, wallParams.minM[f],
                    Double.POSITIVE_INFINITY);
        }
        if (tagParams.maxRangeM != pushedRangeM) {
            configureEstimator();
        }
    }

    // the estimator takes its values through its setters, never est.tunable(true)
    private void configureEstimator() {
        pushedRangeM = tagParams.maxRangeM;
        Vision.configure(est, estimatorMode, EST_MAX_AGE_MS, estMaxJumpInches, EST_RECOVER_FRAMES, EST_MAX_SPIN_DPS,
                EST_MAX_SPEED_IPS, pushedRangeM / INCH_M, EST_ODO_STD_INCHES, EST_ODO_STD_RAD);
    }

    /** FTC-frame x (in) of a field point (m). */
    public static double ftcX(double xM, double yM) {
        return (FieldFrames.HALF_M - yM) / INCH_M;
    }

    /** FTC-frame y (in) of a field point (m). */
    public static double ftcY(double xM, double yM) {
        return (xM - FieldFrames.HALF_M) / INCH_M;
    }

    /** FTC-frame heading of a field heading. */
    public static double ftcHeading(double hRad) {
        return Angles.normalize(hRad + 0.5 * Math.PI);
    }

    /** Seeds the best pose at the next accepted reading. */
    public void seed(PoseSeed s) {
        if (s.valid()) {
            pendingSeed.copyFrom(s);
            seedPending = true;
            seedWaitImuYaw = Double.NaN;
        }
    }

    public KineticPoseEstimator estimator() {
        return est;
    }

    /** Pedro is following a path (its view must not snap). */
    public void setPedroFollowing(boolean following) {
        pedroFollowing = following;
    }

    /** The turret angle at raw count 0 and the lift counts at the lower stop. */
    public void setMechanismZeros(double turretZeroRad, long liftZeroCounts) {
        this.turretZeroRad = turretZeroRad;
        this.liftZeroCounts = liftZeroCounts;
    }

    /** Only this CELL's tags count while a shot is armed; -1, -1 for none. */
    public void setGoalCell(int hive, int cell) {
        tags.setGoal(hive, cell);
    }

    public PoseViews views() {
        return views;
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

    /** This loop's update record {@code i} ({@link #REC_ANCHOR} ...). */
    public UpdateRecord record(int i) {
        return records[i];
    }

    /** The best pose has been seeded in this OpMode. */
    public boolean seeded() {
        return range.seeded();
    }

    /** A seed landed on this loop. */
    public boolean seededThisLoop() {
        return seededNow;
    }

    public boolean pinpointLost() {
        return pinpointLost;
    }

    /** Updates not accepted for this reason since the last seed. */
    public long count(RejectReason reason) {
        return reasonCounts[reason.ordinal()];
    }

    public int lastRangeUpdates() {
        return opRangeUpdates;
    }

    public int lastAnchorUpdates() {
        return opAnchorUpdates;
    }

    public int lastImuUpdates() {
        return opImuUpdates;
    }

    public int lastVisionCalls() {
        return opVision;
    }

    /** The bias of wall sensor {@code face} (mm). */
    public static double wallOffsetMm(int face) {
        return WALL_OFFSET_MM[face];
    }

    /** SHADOW (the default: the estimator only watches) or APPLY, which the sim compares against. Setup only. */
    public void setEstimatorMode(int mode) {
        estimatorMode = mode;
        configureEstimator();
    }

    public int estimatorMode() {
        return estimatorMode;
    }

    /** Tests only. */
    void setEstimatorMaxJumpInches(double inches) {
        estMaxJumpInches = inches;
        configureEstimator();
    }

    /** A new OpMode: no seed, empty histories. */
    public void reset() {
        seedPending = false;
        seedWaitImuYaw = Double.NaN;
        seedImuYaw = Double.NaN;
        resetPending = false;
        everSeeded = false;
        seededNow = false;
        range.clear();
        odomHistory.clear();
        mechHistory.clear();
        walls.clear();
        wallSensors.clear();
        anchors.clear();
        tags.clear();
        vision.clear();
        views.reset();
        haveOdo = false;
        pinpointLost = false;
        readySinceNs = NEVER;
        lastAcceptedNs = NEVER;
        lastResetCount = Integer.MIN_VALUE;
        ownSuspect = false;
        headingUnconfirmed = false;
        vel.reset();
        foldPending = false;
        estFed = false;
        lastTagNs = NEVER;
        lastAnchorNs = NEVER;
        Arrays.fill(lastWallNs, NEVER);
        clearCorrections();
        lastReject = RejectReason.NONE;
        fixTagMask = 0;
    }

    private void clearCorrections() {
        corrTotX = 0;
        corrTotY = 0;
        corrTotH = 0;
        prevBestValid = false;
        Arrays.fill(reasonCounts, 0L);
    }

    /** One loop: reads this loop's inputs and the guards' signals, and fills {@code out}. */
    public void update(LocFrame in, PoseState out) {
        LocSignals sig = in.signals;
        OdometryInputs odo = in.odometry;
        refreshTuning();
        nowNs = in.ctx.nowNs;
        dt = in.ctx.dtCappedS;
        in.hives.setLimits(HIVE_FRAMES, HIVE_CONFIRM_S, HIVE_TIP_S);
        for (int i = 0; i < RECORDS; i++) {
            records[i].clear();
        }
        opRangeUpdates = 0;
        opAnchorUpdates = 0;
        opImuUpdates = 0;
        opVision = 0;
        relocalized = false;
        seededNow = false;

        readOdometry(odo, sig);
        pushMechanisms(in);
        boolean back = pinpointHealth(odo, in.imu, sig);
        range.beginLoop(ox, oy, oh);
        absorbJumps(back, odo, in.match.phase, sig);
        if (seedPending && accepted) {
            applySeed();
        } else if (seedPending && !finite(seedWaitImuYaw)) {
            seedWaitImuYaw = lastImuYaw;
        }
        predict(odo, sig);
        imuHeadingUpdate(sig);
        rangeUpdates(in, odo, sig);
        if (range.seeded()) {
            takeTPose();
            if (accepted && !pinpointLost) {
                passToEstimator(odo.sampleNs);
            }
        }
        checkFold(sig);
        if (accepted && !pinpointLost) {
            tagUpdates(in, odo, sig);
        }
        foldCorrection();
        if (range.seeded()) {
            takeBestPose();
        }
        updateVelocity(odo);
        trackCorrection(out);
        fill(out, sig, odo);
        if (accepted) {
            haveOdo = true;
            lastOdoX = ox;
            lastOdoY = oy;
            lastOdoH = oh;
        }
        updateViews(odo, sig);
        finishRecords(out, sig);
    }

    private void readOdometry(OdometryInputs odo, LocSignals sig) {
        accepted = sig.odomAccepted;
        boolean hold = !accepted && haveOdo;
        ox = hold ? lastOdoX : sig.odomXM;
        oy = hold ? lastOdoY : sig.odomYM;
        oh = hold ? lastOdoH : sig.odomHeadingRad;
        clearStep();
        if (accepted) {
            odomHistory.push(odo.sampleNs, ox, oy, oh);
            if (haveOdo) {
                dox = ox - lastOdoX;
                doy = oy - lastOdoY;
                dth = Angles.normalize(oh - lastOdoH);
            }
        }
    }

    /** No robot motion this loop: the odometry jumped or the pose was set. */
    private void clearStep() {
        dox = 0;
        doy = 0;
        dth = 0;
    }

    private void pushMechanisms(LocFrame in) {
        TurretInputs t = in.turret;
        LiftInputs l = in.lift;
        mechHistory.push(t.sampleNs, t.rawCounts / QbConfig.Turret.COUNTS_PER_RAD + turretZeroRad,
                (l.rawCounts - liftZeroCounts) / QbConfig.Lift.COUNTS_PER_M, t.connected && in.turretZeroValid,
                l.connected && in.liftZeroKnown && !in.ehLost);
    }

    /** Steps PINPOINT_LOST; true on the loop the Pinpoint comes back. */
    private boolean pinpointHealth(OdometryInputs odo, ImuInputs imu, LocSignals sig) {
        if (imu.connected && imu.fresh && finite(imu.yawRad)) {
            lastImuYaw = imu.yawRad;
        }
        if (accepted) {
            lastAcceptedNs = nowNs;
        }
        if (!pinpointLost && everSeeded && (odo.status.isPodFault() || (!accepted && lastAcceptedNs != NEVER
                && (nowNs - lastAcceptedNs) * 1e-9 > PINPOINT_LOST_S))) {
            pinpointLost = true;
            readySinceNs = NEVER;
            lostBestX = bestX;
            lostBestY = bestY;
            lostBestH = bestH;
            lostDriverH = views.driverHeadingRad();
            lostImuYaw = lastImuYaw;
            sig.raise(LocSignals.EVT_PINPOINT_LOST);
        }
        if (!pinpointLost) {
            return false;
        }
        if (!accepted) {
            readySinceNs = NEVER;
            return false;
        }
        if (readySinceNs == NEVER) {
            readySinceNs = nowNs;
        }
        if ((nowNs - readySinceNs) * 1e-9 < PINPOINT_BACK_S) {
            return false;
        }
        pinpointLost = false;
        return true;
    }

    /** Re-takes {@code T} when the odometry frame moved without the robot: a Pinpoint return or a confirmed reset. */
    private void absorbJumps(boolean pinpointBack, OdometryInputs odo, MatchInputs.Phase phase, LocSignals sig) {
        boolean resetJump = sig.resetSeen;
        if (odo.resetCount != lastResetCount) {
            resetJump |= lastResetCount != Integer.MIN_VALUE;
            resetPending = resetJump;
            lastResetCount = odo.resetCount;
        }
        // an INIT zero refuses some readings; the first accepted one is in the new frame, often too near for a jump
        boolean newFrame = resetPending && accepted && phase == MatchInputs.Phase.INIT
                && (dox * dox + doy * doy > ZERO_STEP_M * ZERO_STEP_M || Math.abs(dth) > ZERO_STEP_RAD);
        if (accepted) {
            resetPending = false;
        }
        double headingBefore = pinpointBack ? lostBestH : tPoseH;
        double driverBefore = pinpointBack ? lostDriverH : views.driverHeadingRad();
        if (pinpointBack) {
            // hold the position, and apply the turn the IMU saw during the loss
            double turn = finite(lostImuYaw) && finite(lastImuYaw) ? Angles.normalize(lastImuYaw - lostImuYaw) : 0.0;
            double h = Angles.normalize(lostBestH + turn);
            range.seed(lostBestX, lostBestY, h);
            unc.resetDiagonal(RESEED_POS_M, RESEED_POS_M, RESEED_HEAD_RAD);
            resetEstimator(lostBestX, lostBestY, h);
            ownSuspect = true;
            walls.clear();
            sig.raise(LocSignals.EVT_PINPOINT_BACK);
            records[REC_FOLD].source = UpdateRecord.SOURCE_RESEED;
        } else if ((resetJump || newFrame) && range.seeded() && accepted && prevBestValid) {
            // in INIT the IMU tells a real turn from the Pinpoint's drift before its zero
            boolean byImu = newFrame && sig.imuHealthy && finite(seedImuYaw) && finite(lastImuYaw);
            range.seed(tPoseX, tPoseY,
                    byImu ? Angles.normalize(seedH + Angles.normalize(lastImuYaw - seedImuYaw)) : tPoseH);
            if (resetJump && phase != MatchInputs.Phase.INIT && !sig.ownInitZero) {
                unc.inflate(RESET_INFLATE_POS_M, RESET_INFLATE_POS_M, RESET_INFLATE_HEAD_RAD);
            }
        } else {
            return;
        }
        // the views follow the raw odometry: without this, Pedro drives on from the old frame
        views.reset();
        views.setDriverForward(driverBefore + Angles.normalize(range.bestH() - headingBefore), driverSource(sig));
        relocalized = true;
        clearStep();
    }

    private void applySeed() {
        // a seed that waited out a Pinpoint dropout: add the turn the IMU saw meanwhile
        double h = finite(seedWaitImuYaw) && finite(lastImuYaw)
                ? Angles.normalize(pendingSeed.headingRad + Angles.normalize(lastImuYaw - seedWaitImuYaw))
                : pendingSeed.headingRad;
        seedWaitImuYaw = Double.NaN;
        seedH = h;
        seedImuYaw = lastImuYaw;
        range.seed(pendingSeed.xM, pendingSeed.yM, h);
        unc.reset(pendingSeed.sigmaNormalM, pendingSeed.sigmaAlongM, pendingSeed.sigmaHeadingRad,
                pendingSeed.wallNormalRad);
        resetEstimator(range.bestX(), range.bestY(), range.bestH());
        views.reset();
        views.setDriverForward(range.bestH(), range.odoH());
        walls.clear();
        anchors.clear();
        seedPending = false;
        everSeeded = true;
        seedSeq = pendingSeed.seq;
        ownSuspect = false;
        headingUnconfirmed = false;
        pinpointLost = false;
        clearCorrections();
        seededNow = true;
        relocalized = true;
        clearStep();
    }

    private void resetEstimator(double x, double y, double h) {
        est.reset(ftcX(x, y), ftcY(x, y), ftcHeading(h));
        estFed = false;
        foldPending = false;
        takeTPose();
    }

    private void takeTPose() {
        tPoseX = range.bestX();
        tPoseY = range.bestY();
        tPoseH = range.bestH();
    }

    private void predict(OdometryInputs odo, LocSignals sig) {
        if (!range.seeded()) {
            return;
        }
        if (sig.raised(LocSignals.EVT_HEADING_DISAGREE)) {
            headingUnconfirmed = true; // only a tag fit with its own heading settles which one is right
            unc.inflate(0.0, 0.0, sig.headingDoubtRad);
        }
        if (!accepted) {
            double sp = vel.speed() * dt;
            unc.inflate(sp, sp, 0.0);
        } else if (!seededNow) {
            boolean rateOut = odo.deviceHz > 0 && (odo.deviceHz < RATE_MIN_HZ || odo.deviceHz > RATE_MAX_HZ);
            unc.setNoiseScale(rateOut ? RATE_OUT_NOISE_K : 1.0, imuMode(sig) ? IMU_MODE_NOISE_K : 1.0);
            double tiltFactor = sig.tiltState == TiltState.TILT_UNKNOWN ? 1.0
                    : sig.tiltState == TiltState.TILTED ? sig.tiltFactor : 0.0;
            boolean moving = Math.sqrt(dox * dox + doy * doy) > 0 || dth != 0;
            unc.predict(dox, doy, dth, moving ? dt : 0.0, tiltFactor, range.offsetHeadingRad(), range.bestH());
        }
    }

    private static boolean imuMode(LocSignals sig) {
        return sig.headingMode == PoseState.HeadingSource.IMU;
    }

    private void imuHeadingUpdate(LocSignals sig) {
        if (!imuMode(sig) || !sig.imuHeadingFresh || !range.seeded() || pinpointLost) {
            return;
        }
        UpdateRecord rec = records[REC_IMU];
        rec.source = UpdateRecord.SOURCE_IMU_HEADING;
        double z = Angles.normalize(sig.imuYawRad + sig.imuOffsetRad);
        if (range.update1(Angles.normalize(z - range.bestH()), 0.0, 0, 0, 1, IMU_SIGMA_RAD * IMU_SIGMA_RAD, openGate,
                rec)) {
            opImuUpdates++;
        }
    }

    /** The contact anchors (at most one update), then the walls. */
    private void rangeUpdates(LocFrame in, OdometryInputs odo, LocSignals sig) {
        motion.vxMps = vel.vx;
        motion.vyMps = vel.vy;
        motion.omegaRadPerS = accepted && !Double.isNaN(odo.omegaRadPerS) ? odo.omegaRadPerS : 0.0;
        motion.tiltRad = sig.tiltRad;
        motion.tilt = sig.tiltState;
        if (!range.seeded() || pinpointLost || !accepted) {
            return;
        }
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
        if (!range.blockedThisLoop() && anchors.process(nowNs, in.match.alliance, vel.speed(), motion.omegaRadPerS, fwd,
                left, range, records[REC_ANCHOR])) {
            opAnchorUpdates++;
            lastAnchorNs = nowNs;
        }
        opRangeUpdates = walls.process(in.walls, wallSensors, in.ehLost, nowNs, motion, odomHistory, range, unc,
                wallRecords);
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            if (wallRecords[f].accepted) {
                lastWallNs[f] = nowNs;
            }
        }
    }

    private void passToEstimator(long sampleNs) {
        ftcPassedX = ftcX(tPoseX, tPoseY);
        ftcPassedY = ftcY(tPoseX, tPoseY);
        ftcPassedH = ftcHeading(tPoseH);
        est.addOdometry(ftcPassedX, ftcPassedY, ftcPassedH, sampleNs);
        estFed = true;
    }

    /** The loop after a fold, the estimator's offset must have dropped by the fold. */
    private void checkFold(LocSignals sig) {
        if (!foldPending || !estFed || !accepted) {
            return;
        }
        foldPending = false;
        double ex = est.x() - ftcPassedX - (offBeforeFoldX - foldFtcX);
        double ey = est.y() - ftcPassedY - (offBeforeFoldY - foldFtcY);
        double fold = Math.sqrt(foldFtcX * foldFtcX + foldFtcY * foldFtcY);
        if (Math.sqrt(ex * ex + ey * ey) > 0.5 * fold) {
            sig.raise(LocSignals.EVT_EST_FOLD_MISSED);
        }
    }

    private void tagUpdates(LocFrame in, OdometryInputs odo, LocSignals sig) {
        boolean haveOffset = estFed && range.seeded();
        tagCtx.estOffXM = haveOffset ? INCH_M * (est.y() - ftcPassedY) : 0;
        tagCtx.estOffYM = haveOffset ? -INCH_M * (est.x() - ftcPassedX) : 0;
        tagCtx.estOffHRad = haveOffset ? Angles.normalize(est.heading() - ftcPassedH) : 0;
        tagCtx.seeded = range.seeded();
        tagCtx.seedSeq = seedSeq;
        tagCtx.lost = !range.seeded() || unc.sigmaPosMaxM() > LOST_POS_M;
        tagCtx.accelMps2 = vel.accel();
        tagCtx.running = in.match.phase == MatchInputs.Phase.RUNNING;
        tags.process(in, vision, odomHistory, mechHistory, range, unc, est, tagCtx, tagOut, records[REC_TAG]);
        if (tagOut.sent) {
            opVision++;
            if (tagOut.accepted) {
                lastTagNs = tagOut.captureNs;
                fixTagMask = tagOut.tagMask;
                if (tagOut.mode == TagSolver.Mode.FULL && !tagOut.demoted) {
                    headingUnconfirmed = false;
                }
                estRefusingSinceNs = NEVER;
                starvedRaised = false;
            } else if (estRefusingSinceNs == NEVER) {
                estRefusingSinceNs = nowNs;
            } else if (!starvedRaised && (nowNs - estRefusingSinceNs) * 1e-9 > EST_STARVED_S) {
                starvedRaised = true;
                sig.raise(LocSignals.EVT_EST_STARVED);
            }
        }
        if (tagOut.firstLock) {
            range.seed(tagOut.lockXM, tagOut.lockYM, tagOut.lockHRad);
            takeTPose();
            if (!everSeeded) {
                views.setDriverForward(tPoseH, oh);
            }
            everSeeded = true;
            ownSuspect = false;
            headingUnconfirmed = false;
            relocalized = true;
            lastTagNs = tagOut.captureNs;
            fixTagMask = tagOut.tagMask;
            passToEstimator(odo.sampleNs); // the lock reset the estimator
        }
    }

    /** APPLY only: folds the estimator's correction into {@code T}. */
    private void foldCorrection() {
        double cx = est.correctionX();
        double cy = est.correctionY();
        double ch = est.correctionHeading();
        if (!est.correctedThisLoop()
                || Math.sqrt(cx * cx + cy * cy) + FOLD_HEADING_WEIGHT * Math.abs(Angles.normalize(ch)) < FOLD_MIN_SIZE) {
            return;
        }
        offBeforeFoldX = est.x() - ftcPassedX;
        offBeforeFoldY = est.y() - ftcPassedY;
        foldFtcX = cx;
        foldFtcY = cy;
        foldPending = true;
        range.foldEstimatorCorrection(INCH_M * cy, -INCH_M * cx, ch);
        UpdateRecord rec = records[REC_FOLD];
        rec.source = UpdateRecord.SOURCE_FOLD;
        rec.accepted = true;
        rec.dxM = INCH_M * cy;
        rec.dyM = -INCH_M * cx;
        rec.dHRad = ch;
    }

    /** {@code T o odo} plus the estimator's offset; with no offset the pose passes through untouched, bit for bit. */
    private void takeBestPose() {
        bestX = tPoseX;
        bestY = tPoseY;
        bestH = tPoseH;
        if (!estFed) {
            return;
        }
        double offX = est.x() - ftcPassedX;
        double offY = est.y() - ftcPassedY;
        double offH = est.heading() - ftcPassedH;
        if (offX != 0.0 || offY != 0.0 || offH != 0.0) {
            bestX = tPoseX + INCH_M * offY;
            bestY = tPoseY - INCH_M * offX;
            bestH = Angles.normalize(tPoseH + Angles.normalize(offH));
        }
    }

    private void updateVelocity(OdometryInputs odo) {
        v2[0] = 0;
        v2[1] = 0;
        if (accepted && finite(odo.vxMmPerS) && finite(odo.vyMmPerS)) {
            range.rotate(odo.vxMmPerS * 0.001, odo.vyMmPerS * 0.001, v2);
        }
        vel.update(v2[0], v2[1], dt);
    }

    /** Adds this loop's correction: the best pose against {@code last} carried by the odometry. */
    private void trackCorrection(PoseState last) {
        if (!range.seeded()) {
            return;
        }
        if (prevBestValid && !seededNow) {
            double c = StrictMath.cos(range.offsetHeadingRad());
            double s = StrictMath.sin(range.offsetHeadingRad());
            double cdx = bestX - (last.xM + c * dox - s * doy);
            double cdy = bestY - (last.yM + s * dox + c * doy);
            corrTotX += cdx;
            corrTotY += cdy;
            corrTotH += Angles.normalize(bestH - (last.headingRad + dth));
            if (tagOut.accepted) {
                tags.noteCorrection(cdx, cdy);
            }
            double drag = tags.takeSuspectM();
            if (drag > 0.0) {
                unc.inflate(drag, drag, 0.0); // the claimed sigma covers what the moving tags did
            }
        }
        prevBestValid = true;
    }

    private void fill(PoseState out, LocSignals sig, OdometryInputs odo) {
        out.sampleNs = odo.sampleNs;
        out.xM = bestX;
        out.yM = bestY;
        out.headingRad = bestH;
        out.vxMps = vel.vx;
        out.vyMps = vel.vy;
        out.omegaRadps = !Double.isNaN(odo.omegaRadPerS) && !pinpointLost ? odo.omegaRadPerS : 0.0;
        out.axMps2 = vel.ax;
        out.ayMps2 = vel.ay;
        unc.covariance(p9);
        out.setCovariance(p9);
        out.fixAgeS = age(odo.sampleNs, lastTagNs);
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            out.wallFixAgeS[f] = age(nowNs, lastWallNs[f]);
        }
        out.anchorAgeS = age(nowNs, lastAnchorNs);
        out.headingSource = sig.headingMode;
        out.headingSuspect = sig.headingSuspect || ownSuspect;
        out.tiltState = sig.tiltState;
        out.tiltRad = sig.tiltRad;
        out.tiltRateRadPerS = sig.tiltRateRadPerS;
        out.imuBurst = sig.imuBurst;
        out.fixTagMask = fixTagMask;
        out.correctionTotalXM = corrTotX;
        out.correctionTotalYM = corrTotY;
        out.correctionTotalHRad = corrTotH;
        out.relocalizedThisLoop = relocalized;
        out.updateTrust(pinpointLost || !range.seeded(), LOCKED_POS_M,
                headingUnconfirmed ? -1.0 : LOCKED_HEAD_RAD, FIX_WINDOW_S, LOST_POS_M);
        out.setHold(sig.hold, sig.holdReason);
    }

    private static double age(long nowNs, long thenNs) {
        return thenNs == NEVER ? Double.POSITIVE_INFINITY : Math.max(0.0, (nowNs - thenNs) * 1e-9);
    }

    private double driverSource(LocSignals sig) {
        return imuMode(sig) && finite(lastImuYaw) ? lastImuYaw : oh;
    }

    private void updateViews(OdometryInputs odo, LocSignals sig) {
        double driverSource = driverSource(sig);
        if (sig.headingMode != lastHeadingMode) {
            views.setDriverForward(views.driverHeadingRad(), driverSource); // no jump on the switch
            lastHeadingMode = sig.headingMode;
        }
        if (range.seeded()) {
            views.update(bestX, bestY, bestH, ox, oy, oh, odo.vxMmPerS * 0.001, odo.vyMmPerS * 0.001, dt,
                    pedroFollowing, driverSource);
        }
    }

    private void finishRecords(PoseState out, LocSignals sig) {
        if (!sig.odomAccepted && sig.odomReason.isRefusal()) {
            lastReject = sig.odomReason;
        }
        out.lastUpdateD2 = Double.NaN;
        out.lastUpdateDof = 0;
        out.lastUpdateKind = "";
        for (int i = 0; i < RECORDS; i++) {
            UpdateRecord r = records[i];
            if (r.source == UpdateRecord.SOURCE_NONE || r.source == UpdateRecord.SOURCE_FOLD
                    || r.source == UpdateRecord.SOURCE_RESEED) {
                continue;
            }
            if (!r.accepted) {
                reasonCounts[r.reason.ordinal()]++;
            }
            if (r.reason.isRefusal()) {
                lastReject = r.reason;
            }
            if (r.accepted && !Double.isNaN(r.d2)) {
                out.lastUpdateD2 = r.d2;
                out.lastUpdateDof = r.dof;
                out.lastUpdateKind = KINDS[r.source];
            }
        }
        out.lastReject = lastReject;
        out.rangeUpdatedThisLoop = opRangeUpdates > 0 || opAnchorUpdates > 0;
        out.foldedThisLoop = records[REC_FOLD].accepted;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
