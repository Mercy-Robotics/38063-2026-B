package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * What the shot solver, check, and fire gate read in one loop, built by {@code ShotStep} from logged sources only, so
 * replay gives the same answers. SI units, frame F.
 */
public final class ShotInputs {
    /** The age given to a missing sample (s): older than any limit. */
    public static final double MISSING_AGE_S = 1.0e9;

    /** {@link #validate} bits: the groups it found non-finite. */
    public static final int MISS_POSE = 1;
    public static final int MISS_VELOCITY = 1 << 1;
    public static final int MISS_COVARIANCE = 1 << 2;
    public static final int MISS_FIX_AGE = 1 << 3;
    public static final int MISS_TURRET = 1 << 4;
    public static final int MISS_HOOD = 1 << 5;
    public static final int MISS_WHEEL = 1 << 6;
    public static final int MISS_LIFT = 1 << 7;
    public static final int MISS_GATE = 1 << 8;
    public static final int MISS_IMU = 1 << 9;
    public static final int MISS_TIMING = 1 << 10;
    public static final int MISS_BATTERY = 1 << 11;
    public static final int MISS_CAMERA = 1 << 12;
    public static final int MISS_MATCH = 1 << 13;

    // Pose and motion: the localizer's best estimate, unslewed.
    public boolean poseValid;
    public double xM;
    public double yM;
    public double thetaRad;
    public boolean velocityValid;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    public double axMps2;
    public double ayMps2;
    public double alphaRadPerS2;
    /** m^2, rad^2. */
    public double covXX;
    public double covXY;
    public double covYY;
    public double covTT;
    /** 1 sigma. */
    public double velSdMps;
    public double omegaSdRadPerS;
    /** LOCKED trust, not held, and the heading not suspect. */
    public boolean poseTrusted;
    public boolean headingSuspect;
    /** Age of the last accepted vision fix (s). */
    public double fixAgeS = MISSING_AGE_S;
    public double drivenSinceFixM;

    // Turret.
    public boolean turretValid;
    public double turretRad;
    public double turretRateRadPerS;
    public boolean turretZeroValid;
    public double turretAgeS = MISSING_AGE_S;

    // Hood.
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    public boolean hoodStallRelease;
    public double hoodAgeS = MISSING_AGE_S;

    // Wheel: from WheelSpeedObserver, never the setpoint.
    public boolean wheelValid;
    public double wheelRadPerS;
    public double wheelVarRel;
    /** The observer's prediction at the release (rad/s). */
    public double wheelAtReleaseRadPerS;
    public double wheelAgeS = MISSING_AGE_S;

    // Lift. Unknown refuses.
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;
    public boolean liftMoving;

    // Ball and gate.
    public BallType piece = BallType.UNKNOWN;
    public boolean ballStaged;
    /** Their drag slows the throw; an unknown count is 4. */
    public int ballsAboard = 1;
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    public boolean gateFault;

    // HIVE.
    /** HiveModel FIT_* code; -1 unknown. */
    public int hiveTiltCode = -1;
    public boolean hiveMidTip;
    /** Our up CELL has enough balls in it or in the air. */
    public boolean tipDue;

    // IMU. A silent IMU is never level.
    public boolean imuValid;
    public double pitchRad;
    public double rollRad;
    /** Largest pitch or roll rate over the rocking window. */
    public double tiltRateRadPerS;
    public boolean tiltRateWindowFull;
    /** The IMU is read every loop now. */
    public boolean imuFast;
    public boolean tiltUnknown;
    public double imuAgeS = MISSING_AGE_S;
    public double imuReadPeriodS;

    // Timing and health.
    public double tNowS;
    /** Median read-to-write time of earlier loops (s). */
    public double readToWriteS;
    public double pwmFrameS;
    public boolean loopOverrun;
    public boolean ehLost;
    public boolean batteryValid;
    public double batteryV;
    /** The indexer's volts over its limit while feeding, over 0 to 1. */
    public double feedFrac = 1.0;

    // Driver and match.
    public boolean holdFire;
    /** {@code MatchInputs.Phase} ordinal. */
    public int matchPhaseCode;
    /** {@code MatchInputs.Kind} ordinal. */
    public int opModeKindCode;
    public double timeLeftS;
    public boolean surfaceRebuilding;

    // Camera-relative aim: the latest tag vector of our CELL.
    public boolean cellTagsVisible;
    /** Camera to aim point at capture, field frame (m). */
    public double camAimX;
    public double camAimY;
    public double camAimZ;
    public double camCaptureS;
    public double camAgeS = MISSING_AGE_S;

    public final ShotTarget target = new ShotTarget();

    /** The {@code MISS_*} bits of the last {@link #validate}. */
    public int missingBits;

    /** Every source missing or unknown. */
    public void reset() {
        poseValid = false;
        xM = 0.0;
        yM = 0.0;
        thetaRad = 0.0;
        velocityValid = false;
        vxMps = 0.0;
        vyMps = 0.0;
        omegaRadPerS = 0.0;
        axMps2 = 0.0;
        ayMps2 = 0.0;
        alphaRadPerS2 = 0.0;
        covXX = 0.0;
        covXY = 0.0;
        covYY = 0.0;
        covTT = 0.0;
        velSdMps = 0.0;
        omegaSdRadPerS = 0.0;
        poseTrusted = false;
        headingSuspect = false;
        fixAgeS = MISSING_AGE_S;
        drivenSinceFixM = 0.0;
        turretValid = false;
        turretRad = 0.0;
        turretRateRadPerS = 0.0;
        turretZeroValid = false;
        turretAgeS = MISSING_AGE_S;
        hoodFeedbackValid = false;
        hoodRad = 0.0;
        hoodRateRadPerS = 0.0;
        hoodStallRelease = false;
        hoodAgeS = MISSING_AGE_S;
        wheelValid = false;
        wheelRadPerS = 0.0;
        wheelVarRel = 0.0;
        wheelAtReleaseRadPerS = 0.0;
        wheelAgeS = MISSING_AGE_S;
        liftKnown = false;
        liftM = 0.0;
        liftSpeedMps = 0.0;
        liftMoving = false;
        piece = BallType.UNKNOWN;
        ballStaged = false;
        ballsAboard = 1;
        gateKnown = false;
        gatePhaseRad = 0.0;
        gateRateRadPerS = 0.0;
        gateFault = false;
        hiveTiltCode = -1;
        hiveMidTip = false;
        tipDue = false;
        imuValid = false;
        pitchRad = 0.0;
        rollRad = 0.0;
        tiltRateRadPerS = 0.0;
        tiltRateWindowFull = false;
        imuFast = false;
        tiltUnknown = false;
        imuAgeS = MISSING_AGE_S;
        imuReadPeriodS = 0.0;
        tNowS = 0.0;
        readToWriteS = 0.0;
        pwmFrameS = 0.0;
        loopOverrun = false;
        ehLost = false;
        batteryValid = false;
        batteryV = 0.0;
        feedFrac = 1.0;
        holdFire = false;
        matchPhaseCode = 0;
        opModeKindCode = 0;
        timeLeftS = 0.0;
        surfaceRebuilding = false;
        cellTagsVisible = false;
        camAimX = 0.0;
        camAimY = 0.0;
        camAimZ = 0.0;
        camCaptureS = 0.0;
        camAgeS = MISSING_AGE_S;
        target.clear();
        missingBits = 0;
    }

    /**
     * Fails closed: marks each group with a non-finite value or a bad age as missing (flag false, values 0, age {@link
     * #MISSING_AGE_S}). Returns the {@code MISS_*} bits.
     */
    public int validate() {
        int bits = 0;
        if (!finite3(xM, yM, thetaRad)) {
            bits |= MISS_POSE;
            poseValid = false;
            poseTrusted = false;
            xM = 0.0;
            yM = 0.0;
            thetaRad = 0.0;
        }
        if (!finite3(vxMps, vyMps, omegaRadPerS) || !finite3(axMps2, ayMps2, alphaRadPerS2)
                || !finite2(velSdMps, omegaSdRadPerS)) {
            bits |= MISS_VELOCITY;
            velocityValid = false;
            vxMps = 0.0;
            vyMps = 0.0;
            omegaRadPerS = 0.0;
            axMps2 = 0.0;
            ayMps2 = 0.0;
            alphaRadPerS2 = 0.0;
            velSdMps = 0.0;
            omegaSdRadPerS = 0.0;
        }
        if (!finite2(covXX, covXY) || !finite2(covYY, covTT) || !Double.isFinite(drivenSinceFixM)) {
            bits |= MISS_COVARIANCE;
            poseTrusted = false;
            covXX = 0.0;
            covXY = 0.0;
            covYY = 0.0;
            covTT = 0.0;
            drivenSinceFixM = 0.0;
        }
        if (!validAge(fixAgeS)) {
            bits |= MISS_FIX_AGE;
            fixAgeS = MISSING_AGE_S;
        }
        if (!finite2(turretRad, turretRateRadPerS) || !validAge(turretAgeS)) {
            bits |= MISS_TURRET;
            turretValid = false;
            turretRad = 0.0;
            turretRateRadPerS = 0.0;
            turretAgeS = MISSING_AGE_S;
        }
        if (!finite2(hoodRad, hoodRateRadPerS) || !validAge(hoodAgeS)) {
            bits |= MISS_HOOD;
            hoodFeedbackValid = false;
            hoodRad = 0.0;
            hoodRateRadPerS = 0.0;
            hoodAgeS = MISSING_AGE_S;
        }
        if (!finite3(wheelRadPerS, wheelVarRel, wheelAtReleaseRadPerS) || !validAge(wheelAgeS)) {
            bits |= MISS_WHEEL;
            wheelValid = false;
            wheelRadPerS = 0.0;
            wheelVarRel = 0.0;
            wheelAtReleaseRadPerS = 0.0;
            wheelAgeS = MISSING_AGE_S;
        }
        if (!finite2(liftM, liftSpeedMps)) {
            bits |= MISS_LIFT;
            liftKnown = false;
            liftM = 0.0;
            liftSpeedMps = 0.0;
        }
        if (!finite2(gatePhaseRad, gateRateRadPerS)) {
            bits |= MISS_GATE;
            gateKnown = false;
            gatePhaseRad = 0.0;
            gateRateRadPerS = 0.0;
        }
        if (!finite3(pitchRad, rollRad, tiltRateRadPerS) || !validAge(imuAgeS) || !Double.isFinite(imuReadPeriodS)) {
            bits |= MISS_IMU;
            imuValid = false;
            pitchRad = 0.0;
            rollRad = 0.0;
            tiltRateRadPerS = 0.0;
            tiltRateWindowFull = false;
            imuAgeS = MISSING_AGE_S;
            imuReadPeriodS = 0.0;
        }
        if (!finite3(tNowS, readToWriteS, pwmFrameS) || readToWriteS < 0.0 || pwmFrameS < 0.0) {
            bits |= MISS_TIMING;
            if (!Double.isFinite(tNowS)) {
                tNowS = 0.0;
            }
            if (!Double.isFinite(readToWriteS) || readToWriteS < 0.0) {
                readToWriteS = 0.0;
            }
            if (!Double.isFinite(pwmFrameS) || pwmFrameS < 0.0) {
                pwmFrameS = 0.0;
            }
        }
        if (!Double.isFinite(batteryV)) {
            bits |= MISS_BATTERY;
            batteryValid = false;
            batteryV = 0.0;
        }
        if (!(feedFrac > 0.0 && feedFrac <= 1.0)) { // no battery reading
            feedFrac = 1.0;
        }
        if (!finite3(camAimX, camAimY, camAimZ) || !Double.isFinite(camCaptureS) || !validAge(camAgeS)) {
            bits |= MISS_CAMERA;
            cellTagsVisible = false;
            camAimX = 0.0;
            camAimY = 0.0;
            camAimZ = 0.0;
            camCaptureS = 0.0;
            camAgeS = MISSING_AGE_S;
        }
        if (!Double.isFinite(timeLeftS)) {
            bits |= MISS_MATCH;
            timeLeftS = 0.0;
        }
        missingBits = bits;
        return bits;
    }

    private static boolean finite2(double a, double b) {
        return Double.isFinite(a) && Double.isFinite(b);
    }

    private static boolean finite3(double a, double b, double c) {
        return Double.isFinite(a) && Double.isFinite(b) && Double.isFinite(c);
    }

    private static boolean validAge(double ageS) {
        return Double.isFinite(ageS) && ageS >= 0.0;
    }
}
