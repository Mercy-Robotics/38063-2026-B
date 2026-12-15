package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * The localization output (LOCALIZATION.md 11.1), filled in place once per loop by {@code QbLocalizer} (step 5) and
 * read by the shot solver, the Pedro view, the planner, and the drive step ({@code RobotState.loc}, CORE phase B, G10).
 * Frame F (team field frame), SI units. Plain fields; nothing here allocates after construction.
 * <p>
 * Besides the 11.1 fields it carries the drive hold of the auto-spin guards (G11): while {@link #driveHold} is set in AUTO,
 * the drive step writes exactly 0 to the four drive powers and PedroBridge refuses to follow, for the reason in
 * {@link #holdReason}.
 */
public final class PoseState {
    /** Where the heading comes from (LOCALIZATION.md 6.4): the Pinpoint, or the hub IMU after a TeleOp trip. */
    public enum HeadingSource { PINPOINT, IMU }

    /**
     * Wall faces, in {@link #wallFixAgeS} order: the {@code WallSensorInputs} slots (and the {@code QbTuning.Loc} wall
     * arrays). WallUpdate processes them FRONT, LEFT, REAR, RIGHT (LOCALIZATION.md 4); the slots are not that order.
     */
    public static final int FACE_FRONT = WallSensorInputs.FRONT;
    public static final int FACE_LEFT = WallSensorInputs.LEFT;
    public static final int FACE_RIGHT = WallSensorInputs.RIGHT;
    public static final int FACE_REAR = WallSensorInputs.REAR;
    public static final int FACES = WallSensorInputs.FACES;

    /** The time this pose is for (the Pinpoint sample, ns). */
    public long sampleNs;
    /** Best estimate, frame F. */
    public double xM;
    public double yM;
    public double headingRad;
    /** Field velocity (6.3). */
    public double vxMps;
    public double vyMps;
    public double omegaRadps;
    /** Field acceleration, 0.1 s filter (6.3). */
    public double axMps2;
    public double ayMps2;
    /** Covariance of the best pose at the robot's current position (m^2, m rad, rad^2), 7.1. */
    public double pXX;
    public double pXY;
    public double pXH;
    public double pYY;
    public double pYH;
    public double pHH;
    /** Seconds since the capture time of the last accepted tag update (infinite if none). */
    public double fixAgeS = Double.POSITIVE_INFINITY;
    /** Seconds since the last accepted wall update, per face ({@link #FACE_FRONT} ...). */
    public final double[] wallFixAgeS = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
    /** Seconds since the last accepted contact anchor. */
    public double anchorAgeS = Double.POSITIVE_INFINITY;
    /** 7.5. LOST until the first seed. */
    public Trust trust = Trust.LOST;
    /** PINPOINT, or IMU after a TeleOp HeadingCheck trip (no switching back). */
    public HeadingSource headingSource = HeadingSource.PINPOINT;
    /** The Pinpoint heading is SUSPECT (a restart or confirmed reset, 6.6.7) until a still re-zero or a confirmation. */
    public boolean headingSuspect;
    /** TiltWatch (6.5). */
    public TiltState tiltState = TiltState.LEVEL;
    public double tiltRad;
    /** The largest pitch or roll rate over 0.3 s; valid only while {@link #imuBurst}. */
    public double tiltRateRadPerS;
    /** The IMU is read every loop now (a burst, 6.5). */
    public boolean imuBurst;
    /** Which tag ids (30 to 45, bit id - 30) fed the last accepted tag update (championship L8). */
    public int fixTagMask;
    /** FULL-mode heading residual, low-passed over 5 s (turret zero check, aim-trim hint). */
    public double camYawResidRad;
    /** Sum of every correction since START (x, y, heading), for jump detection by consumers. */
    public double correctionTotalXM;
    public double correctionTotalYM;
    public double correctionTotalHRad;
    /** An escape, a first lock, a re-seed, or an ODOM_RESET happened this loop. */
    public boolean relocalizedThisLoop;
    /** The last refusal of any source (NONE until one), for the INIT screen and the log. */
    public RejectReason lastReject = RejectReason.NONE;
    /** AUTO must hold: exactly 0 drive power, no path (G11; 6.6.5 and 6.6.6). */
    public boolean driveHold;
    /** Why {@link #driveHold} is set (a {@link RejectReason.Kind#HOLD} reason), NONE otherwise. */
    public RejectReason holdReason = RejectReason.NONE;
    /** The hold lasts for the rest of AUTO (a latched trip or gate): an active path is stopped and its leg ends HELD. */
    public boolean holdLatched;
    /**
     * Paths may not run now, in any OpMode (6.2 "paths resume only at LOCKED or COASTING", 6.6.7 SUSPECT): the Pinpoint
     * is unreliable or lost, trust has not come back after a loss, or the heading is SUSPECT and not yet confirmed.
     * PedroBridge refuses new paths and holds an active one at zero power; in AUTO it is also a (non-latched) drive hold.
     */
    public boolean pathBlocked;
    /** Why {@link #pathBlocked} is set (a {@link RejectReason.Kind#HOLD} reason), NONE otherwise. */
    public RejectReason pathBlockReason = RejectReason.NONE;
    /**
     * The innovation of the last accepted update this loop ({@code d2 = nu^T S^-1 nu}; NaN when none), its degrees of
     * freedom, and its source ({@code "TAG"}, {@code "WALL"}, {@code "ANCHOR"}, {@code "IMU_HEADING"}, or {@code ""}): the
     * NIS per source of LOCALIZATION.md 18.2 (the sim's truth scorer reads them; M3 SIM handoff).
     */
    public double lastUpdateD2 = Double.NaN;
    public int lastUpdateDof;
    public String lastUpdateKind = "";
    /** The range layer applied a wall or anchor update this loop (12.3 item 1: never together with a fold). */
    public boolean rangeUpdatedThisLoop;
    /** An APPLY fold of the estimator's correction moved {@code T} this loop. */
    public boolean foldedThisLoop;

    /** The covariance as a row-major 3 x 3 (x, y, heading). */
    public void covariance(double[] out9) {
        out9[0] = pXX;
        out9[1] = pXY;
        out9[2] = pXH;
        out9[3] = pXY;
        out9[4] = pYY;
        out9[5] = pYH;
        out9[6] = pXH;
        out9[7] = pYH;
        out9[8] = pHH;
    }

    /** Sets the covariance from a row-major 3 x 3 (the upper triangle is read). */
    public void setCovariance(double[] p9) {
        pXX = p9[0];
        pXY = p9[1];
        pXH = p9[2];
        pYY = p9[4];
        pYH = p9[5];
        pHH = p9[8];
    }

    /**
     * The position sigma along a bearing and across it (m), for the shot solver (11.1, 11.2): {@code out[0]} =
     * sqrt(u P u) with u = (cos b, sin b), {@code out[1]} = sqrt(v P v) with v = (-sin b, cos b). A negative variance from
     * rounding reads as 0.
     */
    public void sigmaAlongCross(double bearingRad, double[] out) {
        double c = StrictMath.cos(bearingRad);
        double s = StrictMath.sin(bearingRad);
        double along = c * c * pXX + 2.0 * c * s * pXY + s * s * pYY;
        double cross = s * s * pXX - 2.0 * c * s * pXY + c * c * pYY;
        out[0] = Math.sqrt(Math.max(0.0, along));
        out[1] = Math.sqrt(Math.max(0.0, cross));
    }

    /** The position sigma along the worst axis (m): the square root of the larger eigenvalue of the 2 x 2 block (7.5). */
    public double positionSigmaM() {
        double mean = 0.5 * (pXX + pYY);
        double half = 0.5 * (pXX - pYY);
        double big = mean + Math.sqrt(half * half + pXY * pXY);
        return Math.sqrt(Math.max(0.0, big));
    }

    /** The heading sigma (rad). */
    public double headingSigmaRad() {
        return Math.sqrt(Math.max(0.0, pHH));
    }

    /** Seconds since the last tag or anchor fix (the LOCKED window of 7.5 counts either). */
    public double tagOrAnchorAgeS() {
        return Math.min(fixAgeS, anchorAgeS);
    }

    /**
     * Sets {@link #trust} by {@link Trust#classify} from this state's covariance and fix ages.
     *
     * @param lost the Pinpoint is lost (6.2) or there is no seed
     */
    public void updateTrust(boolean lost, double lockedPosM, double lockedHeadRad, double fixWindowS, double lostPosM) {
        trust = Trust.classify(positionSigmaM(), headingSigmaRad(), tagOrAnchorAgeS(), lost, lockedPosM, lockedHeadRad,
                fixWindowS, lostPosM);
    }

    /** Sets or clears the drive hold; clearing also clears the reason. */
    public void setHold(boolean hold, RejectReason reason) {
        driveHold = hold;
        holdReason = hold ? (reason == null ? RejectReason.NONE : reason) : RejectReason.NONE;
    }

    /** Sets or clears the path block ({@link #pathBlocked}); clearing also clears the reason. */
    public void setPathBlock(boolean blocked, RejectReason reason) {
        pathBlocked = blocked;
        pathBlockReason = blocked ? (reason == null ? RejectReason.NONE : reason) : RejectReason.NONE;
    }

    /** Copies every field. */
    public void copyFrom(PoseState o) {
        sampleNs = o.sampleNs;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        vxMps = o.vxMps;
        vyMps = o.vyMps;
        omegaRadps = o.omegaRadps;
        axMps2 = o.axMps2;
        ayMps2 = o.ayMps2;
        pXX = o.pXX;
        pXY = o.pXY;
        pXH = o.pXH;
        pYY = o.pYY;
        pYH = o.pYH;
        pHH = o.pHH;
        fixAgeS = o.fixAgeS;
        System.arraycopy(o.wallFixAgeS, 0, wallFixAgeS, 0, FACES);
        anchorAgeS = o.anchorAgeS;
        trust = o.trust;
        headingSource = o.headingSource;
        headingSuspect = o.headingSuspect;
        tiltState = o.tiltState;
        tiltRad = o.tiltRad;
        tiltRateRadPerS = o.tiltRateRadPerS;
        imuBurst = o.imuBurst;
        fixTagMask = o.fixTagMask;
        camYawResidRad = o.camYawResidRad;
        correctionTotalXM = o.correctionTotalXM;
        correctionTotalYM = o.correctionTotalYM;
        correctionTotalHRad = o.correctionTotalHRad;
        relocalizedThisLoop = o.relocalizedThisLoop;
        lastReject = o.lastReject;
        driveHold = o.driveHold;
        holdReason = o.holdReason;
        holdLatched = o.holdLatched;
        pathBlocked = o.pathBlocked;
        pathBlockReason = o.pathBlockReason;
        lastUpdateD2 = o.lastUpdateD2;
        lastUpdateDof = o.lastUpdateDof;
        lastUpdateKind = o.lastUpdateKind;
        rangeUpdatedThisLoop = o.rangeUpdatedThisLoop;
        foldedThisLoop = o.foldedThisLoop;
    }

    /** Back to the start-of-OpMode state: no pose, LOST, no fix, no hold. */
    public void reset() {
        sampleNs = 0L;
        xM = 0.0;
        yM = 0.0;
        headingRad = 0.0;
        vxMps = 0.0;
        vyMps = 0.0;
        omegaRadps = 0.0;
        axMps2 = 0.0;
        ayMps2 = 0.0;
        pXX = 0.0;
        pXY = 0.0;
        pXH = 0.0;
        pYY = 0.0;
        pYH = 0.0;
        pHH = 0.0;
        fixAgeS = Double.POSITIVE_INFINITY;
        for (int i = 0; i < FACES; i++) {
            wallFixAgeS[i] = Double.POSITIVE_INFINITY;
        }
        anchorAgeS = Double.POSITIVE_INFINITY;
        trust = Trust.LOST;
        headingSource = HeadingSource.PINPOINT;
        headingSuspect = false;
        tiltState = TiltState.LEVEL;
        tiltRad = 0.0;
        tiltRateRadPerS = 0.0;
        imuBurst = false;
        fixTagMask = 0;
        camYawResidRad = 0.0;
        correctionTotalXM = 0.0;
        correctionTotalYM = 0.0;
        correctionTotalHRad = 0.0;
        relocalizedThisLoop = false;
        lastReject = RejectReason.NONE;
        driveHold = false;
        holdReason = RejectReason.NONE;
        holdLatched = false;
        pathBlocked = false;
        pathBlockReason = RejectReason.NONE;
        lastUpdateD2 = Double.NaN;
        lastUpdateDof = 0;
        lastUpdateKind = "";
        rangeUpdatedThisLoop = false;
        foldedThisLoop = false;
    }
}
