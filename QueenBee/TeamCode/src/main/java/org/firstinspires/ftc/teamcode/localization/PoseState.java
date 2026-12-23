package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.io.WallSensorInputs;

/**
 * The localization output, filled in place once per loop by {@code QbLocalizer}. Field frame F, SI units. It also carries
 * the drive hold: while {@link #driveHold} is set in AUTO, the drive step writes exactly 0 and Pedro refuses to follow.
 */
public final class PoseState {
    /** Where the heading comes from: the Pinpoint, or the hub IMU after a TeleOp trip. */
    public enum HeadingSource { PINPOINT, IMU }

    /** Wall faces, in {@link #wallFixAgeS} order: the {@code WallSensorInputs} slots. */
    public static final int FACE_REAR = WallSensorInputs.REAR;
    public static final int FACES = WallSensorInputs.FACES;

    private static final PoseState START = new PoseState();

    /** The time this pose is for (the Pinpoint sample, ns). */
    public long sampleNs;
    /** The best estimate. */
    public double xM;
    public double yM;
    public double headingRad;
    /** Field velocity. */
    public double vxMps;
    public double vyMps;
    public double omegaRadps;
    /** Field acceleration, 0.1 s filter. */
    public double axMps2;
    public double ayMps2;
    /** Covariance of the best pose at the robot's current position (m^2, m rad, rad^2). */
    public double pXX;
    public double pXY;
    public double pXH;
    public double pYY;
    public double pYH;
    public double pHH;
    /** Seconds since the capture time of the last accepted tag update (infinite if none). */
    public double fixAgeS = Double.POSITIVE_INFINITY;
    /** Seconds since the last accepted wall update, per face. */
    public final double[] wallFixAgeS = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
    /** Seconds since the last accepted contact anchor. */
    public double anchorAgeS = Double.POSITIVE_INFINITY;
    /** LOST until the first seed. */
    public Trust trust = Trust.LOST;
    /** IMU after a TeleOp HeadingCheck trip (no switching back). */
    public HeadingSource headingSource = HeadingSource.PINPOINT;
    /** The Pinpoint restarted or reset, so its heading is in doubt until a still re-zero or a confirmation. */
    public boolean headingSuspect;
    public TiltState tiltState = TiltState.LEVEL;
    public double tiltRad;
    /** The largest pitch or roll rate over 0.3 s; valid only while {@link #imuBurst}. */
    public double tiltRateRadPerS;
    /** The IMU is read every loop now. */
    public boolean imuBurst;
    /** Which tag ids (30 to 45, bit id - 30) fed the last accepted tag update. */
    public int fixTagMask;
    /** Sum of every correction since START (x, y, heading), for jump detection by consumers. */
    public double correctionTotalXM;
    public double correctionTotalYM;
    public double correctionTotalHRad;
    /** The pose jumped this loop: an escape, a first lock, a re-seed, or a confirmed odometry reset. */
    public boolean relocalizedThisLoop;
    /** The last refusal of any source (NONE until one), for the INIT screen and the log. */
    public RejectReason lastReject = RejectReason.NONE;
    /** AUTO must hold: exactly 0 drive power, no path. */
    public boolean driveHold;
    /** Why {@link #driveHold} is set, NONE otherwise. */
    public RejectReason holdReason = RejectReason.NONE;
    /** The hold lasts for the rest of AUTO (a latched trip or gate): an active path is stopped and its leg ends HELD. */
    public boolean holdLatched;
    /**
     * Paths may not run now, in any OpMode: the Pinpoint is unreliable or lost, trust has not come back after a loss, or
     * the heading is SUSPECT. In AUTO it is also a drive hold that does not latch.
     */
    public boolean pathBlocked;
    /** Why {@link #pathBlocked} is set, NONE otherwise. */
    public RejectReason pathBlockReason = RejectReason.NONE;
    /**
     * The last accepted update this loop: its squared Mahalanobis distance (NaN when none), degrees of freedom, and source
     * ({@code "TAG"}, {@code "WALL"}, {@code "ANCHOR"}, {@code "IMU_HEADING"}, or {@code ""}). The sim's scorer reads them.
     */
    public double lastUpdateD2 = Double.NaN;
    public int lastUpdateDof;
    public String lastUpdateKind = "";
    /** A wall or anchor update was applied this loop (never together with a fold). */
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

    /** The position sigma along the worst axis (m). */
    public double positionSigmaM() {
        double mean = 0.5 * (pXX + pYY);
        double half = 0.5 * (pXX - pYY);
        double big = mean + Math.sqrt(half * half + pXY * pXY);
        return Math.sqrt(Math.max(0.0, big));
    }

    public double headingSigmaRad() {
        return Math.sqrt(Math.max(0.0, pHH));
    }

    /** Sets {@link #trust}; {@code lost} means the Pinpoint is lost or there is no seed. */
    public void updateTrust(boolean lost, double lockedPosM, double lockedHeadRad, double fixWindowS, double lostPosM) {
        trust = Trust.classify(positionSigmaM(), headingSigmaRad(), Math.min(fixAgeS, anchorAgeS), lost, lockedPosM,
                lockedHeadRad, fixWindowS, lostPosM);
    }

    /** Sets or clears the drive hold; clearing also clears the reason. */
    public void setHold(boolean hold, RejectReason reason) {
        driveHold = hold;
        holdReason = hold ? reason : RejectReason.NONE;
    }

    /** Sets or clears the path block; clearing also clears the reason. */
    public void setPathBlock(boolean blocked, RejectReason reason) {
        pathBlocked = blocked;
        pathBlockReason = blocked ? reason : RejectReason.NONE;
    }

    private void copyFrom(PoseState o) {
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
        copyFrom(START);
    }
}
