package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Everything the shot solver, check, and fire gate read in one loop (SHOT-PHYSICS.md 9.2, 11.1; M4-PLAN.md 3.1): built
 * once per loop by {@code ShotStep} in step 8, filled in place, SI units, field frame F. Each sensor-fed group carries
 * its own validity flag and sample age, so every gate term can fail closed (12.4, S6). {@link #validate} turns any
 * non-finite sensor value into "missing" (its flag false, its value 0, its age {@link #MISSING_AGE_S}), so no NaN or
 * infinity ever reaches the solver (the AUTO-SPIN lesson: reject invalid Pinpoint reads).
 * <p>
 * The M5 sources (ball staged and typed, gate phase and fault, lift state) start as unknown, which the gate refuses
 * (G4): {@link #reset} leaves them that way.
 */
public final class ShotInputs {
    /** The age given to a missing sample (s): older than any limit. */
    public static final double MISSING_AGE_S = 1.0e9;

    /** {@link #validate} bits: which groups it found non-finite. */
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

    // ---- pose and motion (the localizer's best estimate, unslewed; LOCALIZATION.md 11.1)
    /** The pose fields are present and finite. */
    public boolean poseValid;
    public double xM;
    public double yM;
    public double thetaRad;
    /** The velocity and acceleration fields are present and finite (Pinpoint, low-passed). */
    public boolean velocityValid;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    public double axMps2;
    public double ayMps2;
    public double alphaRadPerS2;
    /** Pose covariance (m^2, rad^2). */
    public double covXX;
    public double covXY;
    public double covYY;
    public double covTT;
    /** Velocity and turn-rate spreads (1 sigma). */
    public double velSdMps;
    public double omegaSdRadPerS;
    /** The fused pose is trusted (LOCKED trust, not held, heading not suspect; G23). */
    public boolean poseTrusted;
    /** The heading is SUSPECT, or a HEADING_DISAGREE hold is active (LOCALIZATION.md 6.6). */
    public boolean headingSuspect;
    /** Age of the last accepted vision fix (s). */
    public double fixAgeS = MISSING_AGE_S;
    /** Distance driven since that fix (m), for the pose sigma (11.2). */
    public double drivenSinceFixM;

    // ---- turret (Through Bore, offset zero)
    public boolean turretValid;
    public double turretRad;
    public double turretRateRadPerS;
    public boolean turretZeroValid;
    /** Room to the nearer soft limit (rad, 0 at the limit). */
    public double turretLimitRoomRad;
    public double turretAgeS = MISSING_AGE_S;

    // ---- hood (Axon feedback)
    public boolean hoodFeedbackValid;
    public double hoodRad;
    public double hoodRateRadPerS;
    /** The hood's stall-release flag is set. */
    public boolean hoodStallRelease;
    public double hoodAgeS = MISSING_AGE_S;

    // ---- wheel (WheelSpeedObserver; never the setpoint)
    public boolean wheelValid;
    public double wheelRadPerS;
    public double wheelVarRel;
    /** The observer's own model over tau (5.4). */
    public double wheelAtReleaseRadPerS;
    /** Age of the observer's last encoder input (s); older than one loop refuses. */
    public double wheelAgeS = MISSING_AGE_S;

    // ---- lift (encoder; LiftMachine is M5)
    /** The lift height is known (zeroed and read). Unknown refuses (G4). */
    public boolean liftKnown;
    public double liftM;
    public double liftSpeedMps;
    /** LiftMachine says MOVING. */
    public boolean liftMoving;

    // ---- ball and gate (IndexMachine and GateCrank are M5: unknown until then, which refuses)
    /** The head ball's type; UNKNOWN when untyped. */
    public BallType piece = BallType.UNKNOWN;
    /** A ball sits at the gate (S2). */
    public boolean ballStaged;
    /** The gate crank's phase and rate are known. */
    public boolean gateKnown;
    public double gatePhaseRad;
    public double gateRateRadPerS;
    public boolean gateFault;

    // ---- HIVE (HiveModel)
    /** Our HIVE's tilt state code (HiveModel FIT_*; -1 unknown). */
    public int hiveTiltCode = -1;
    /** Our HIVE is mid-tip or settling. */
    public boolean hiveMidTip;

    // ---- IMU tilt (hub IMU; a silent IMU is never level)
    public boolean imuValid;
    public double pitchRad;
    public double rollRad;
    /** Largest pitch or roll rate over the rocking window (rad/s). */
    public double tiltRateRadPerS;
    /** The rate window is full while the IMU is read every loop. */
    public boolean tiltRateWindowFull;
    /** The IMU is read every loop now (the post-BUMP tilt watch or the armed burst). */
    public boolean imuFast;
    /** LOCALIZATION.md's TILT_UNKNOWN. */
    public boolean tiltUnknown;
    public double imuAgeS = MISSING_AGE_S;
    /** The IMU's real read period now (s). */
    public double imuReadPeriodS;

    // ---- timing and health
    public double tNowS;
    /** The logged median read-to-write time of earlier loops (5.6). */
    public double readToWriteS;
    /** Servo PWM frame period (s). */
    public double pwmFrameS;
    /** The last loop overran the hard limit. */
    public boolean loopOverrun;
    public boolean ehLost;
    public boolean batteryValid;
    public double batteryV;

    // ---- driver and match
    public boolean holdFire;
    /** {@code MatchInputs.Phase} ordinal (0 INIT, 1 RUNNING, 2 STOPPED). */
    public int matchPhaseCode;
    /** {@code MatchInputs.Kind} ordinal. */
    public int opModeKindCode;
    /** Match time left in the current period (s). */
    public double timeLeftS;
    /** A practice surface rebuild runs (SURFACE_REBUILDING). */
    public boolean surfaceRebuilding;

    // ---- camera-relative aim (11.4; G27): the latest own-CELL tag vector
    /** Our up CELL's tags were solved in the latest frame used. */
    public boolean cellTagsVisible;
    /** Camera-to-aim vector in the field frame at capture (m). */
    public double camAimX;
    public double camAimY;
    public double camAimZ;
    /** Capture time (s, the loop clock) and age. */
    public double camCaptureS;
    public double camAgeS = MISSING_AGE_S;

    // ---- target
    /** The target this loop (from HiveModel or FlowerTarget). */
    public final ShotTarget target = new ShotTarget();

    /** What {@link #validate} found missing this loop ({@code MISS_*} bits). */
    public int missingBits;

    /** Every field to its "nothing known" state: every source missing, the M5 sources unknown. */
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
        turretLimitRoomRad = 0.0;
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
        gateKnown = false;
        gatePhaseRad = 0.0;
        gateRateRadPerS = 0.0;
        gateFault = false;
        hiveTiltCode = -1;
        hiveMidTip = false;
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
     * Marks every non-finite sensor-fed value as missing: the group's flag false, its values 0, its age
     * {@link #MISSING_AGE_S}. A negative age is missing too. The timing values (tNowS, readToWriteS, pwmFrameS) and
     * the match time left fall back to 0. Returns the {@code MISS_*} bits found (also kept in {@link #missingBits}).
     * Allocation-free.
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
        if (!finite3(turretRad, turretRateRadPerS, turretLimitRoomRad) || !validAge(turretAgeS)) {
            bits |= MISS_TURRET;
            turretValid = false;
            turretRad = 0.0;
            turretRateRadPerS = 0.0;
            turretLimitRoomRad = 0.0;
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

    /** Copies every field of {@code o}, the target included (a shot record keeps the loop's inputs). */
    public void copyFrom(ShotInputs o) {
        poseValid = o.poseValid;
        xM = o.xM;
        yM = o.yM;
        thetaRad = o.thetaRad;
        velocityValid = o.velocityValid;
        vxMps = o.vxMps;
        vyMps = o.vyMps;
        omegaRadPerS = o.omegaRadPerS;
        axMps2 = o.axMps2;
        ayMps2 = o.ayMps2;
        alphaRadPerS2 = o.alphaRadPerS2;
        covXX = o.covXX;
        covXY = o.covXY;
        covYY = o.covYY;
        covTT = o.covTT;
        velSdMps = o.velSdMps;
        omegaSdRadPerS = o.omegaSdRadPerS;
        poseTrusted = o.poseTrusted;
        headingSuspect = o.headingSuspect;
        fixAgeS = o.fixAgeS;
        drivenSinceFixM = o.drivenSinceFixM;
        turretValid = o.turretValid;
        turretRad = o.turretRad;
        turretRateRadPerS = o.turretRateRadPerS;
        turretZeroValid = o.turretZeroValid;
        turretLimitRoomRad = o.turretLimitRoomRad;
        turretAgeS = o.turretAgeS;
        hoodFeedbackValid = o.hoodFeedbackValid;
        hoodRad = o.hoodRad;
        hoodRateRadPerS = o.hoodRateRadPerS;
        hoodStallRelease = o.hoodStallRelease;
        hoodAgeS = o.hoodAgeS;
        wheelValid = o.wheelValid;
        wheelRadPerS = o.wheelRadPerS;
        wheelVarRel = o.wheelVarRel;
        wheelAtReleaseRadPerS = o.wheelAtReleaseRadPerS;
        wheelAgeS = o.wheelAgeS;
        liftKnown = o.liftKnown;
        liftM = o.liftM;
        liftSpeedMps = o.liftSpeedMps;
        liftMoving = o.liftMoving;
        piece = o.piece;
        ballStaged = o.ballStaged;
        gateKnown = o.gateKnown;
        gatePhaseRad = o.gatePhaseRad;
        gateRateRadPerS = o.gateRateRadPerS;
        gateFault = o.gateFault;
        hiveTiltCode = o.hiveTiltCode;
        hiveMidTip = o.hiveMidTip;
        imuValid = o.imuValid;
        pitchRad = o.pitchRad;
        rollRad = o.rollRad;
        tiltRateRadPerS = o.tiltRateRadPerS;
        tiltRateWindowFull = o.tiltRateWindowFull;
        imuFast = o.imuFast;
        tiltUnknown = o.tiltUnknown;
        imuAgeS = o.imuAgeS;
        imuReadPeriodS = o.imuReadPeriodS;
        tNowS = o.tNowS;
        readToWriteS = o.readToWriteS;
        pwmFrameS = o.pwmFrameS;
        loopOverrun = o.loopOverrun;
        ehLost = o.ehLost;
        batteryValid = o.batteryValid;
        batteryV = o.batteryV;
        holdFire = o.holdFire;
        matchPhaseCode = o.matchPhaseCode;
        opModeKindCode = o.opModeKindCode;
        timeLeftS = o.timeLeftS;
        surfaceRebuilding = o.surfaceRebuilding;
        cellTagsVisible = o.cellTagsVisible;
        camAimX = o.camAimX;
        camAimY = o.camAimY;
        camAimZ = o.camAimZ;
        camCaptureS = o.camCaptureS;
        camAgeS = o.camAgeS;
        target.copyFrom(o.target);
        missingBits = o.missingBits;
    }

    /**
     * Writes every scalar field (for a shot record; the per-loop log recomputes these from the logged inputs). The
     * target is not written: a record that needs it writes the {@code HiveModel} state instead.
     */
    public void write(LogRecord r) {
        r.putBool(poseValid);
        r.putDouble(xM);
        r.putDouble(yM);
        r.putDouble(thetaRad);
        r.putBool(velocityValid);
        r.putDouble(vxMps);
        r.putDouble(vyMps);
        r.putDouble(omegaRadPerS);
        r.putDouble(axMps2);
        r.putDouble(ayMps2);
        r.putDouble(alphaRadPerS2);
        r.putDouble(covXX);
        r.putDouble(covXY);
        r.putDouble(covYY);
        r.putDouble(covTT);
        r.putDouble(velSdMps);
        r.putDouble(omegaSdRadPerS);
        r.putBool(poseTrusted);
        r.putBool(headingSuspect);
        r.putDouble(fixAgeS);
        r.putDouble(drivenSinceFixM);
        r.putBool(turretValid);
        r.putDouble(turretRad);
        r.putDouble(turretRateRadPerS);
        r.putBool(turretZeroValid);
        r.putDouble(turretLimitRoomRad);
        r.putDouble(turretAgeS);
        r.putBool(hoodFeedbackValid);
        r.putDouble(hoodRad);
        r.putDouble(hoodRateRadPerS);
        r.putBool(hoodStallRelease);
        r.putDouble(hoodAgeS);
        r.putBool(wheelValid);
        r.putDouble(wheelRadPerS);
        r.putDouble(wheelVarRel);
        r.putDouble(wheelAtReleaseRadPerS);
        r.putDouble(wheelAgeS);
        r.putBool(liftKnown);
        r.putDouble(liftM);
        r.putDouble(liftSpeedMps);
        r.putBool(liftMoving);
        r.putEnum(piece);
        r.putBool(ballStaged);
        r.putBool(gateKnown);
        r.putDouble(gatePhaseRad);
        r.putDouble(gateRateRadPerS);
        r.putBool(gateFault);
        r.putInt(hiveTiltCode);
        r.putBool(hiveMidTip);
        r.putBool(imuValid);
        r.putDouble(pitchRad);
        r.putDouble(rollRad);
        r.putDouble(tiltRateRadPerS);
        r.putBool(tiltRateWindowFull);
        r.putBool(imuFast);
        r.putBool(tiltUnknown);
        r.putDouble(imuAgeS);
        r.putDouble(imuReadPeriodS);
        r.putDouble(tNowS);
        r.putDouble(readToWriteS);
        r.putDouble(pwmFrameS);
        r.putBool(loopOverrun);
        r.putBool(ehLost);
        r.putBool(batteryValid);
        r.putDouble(batteryV);
        r.putBool(holdFire);
        r.putInt(matchPhaseCode);
        r.putInt(opModeKindCode);
        r.putDouble(timeLeftS);
        r.putBool(surfaceRebuilding);
        r.putBool(cellTagsVisible);
        r.putDouble(camAimX);
        r.putDouble(camAimY);
        r.putDouble(camAimZ);
        r.putDouble(camCaptureS);
        r.putDouble(camAgeS);
        r.putInt(missingBits);
    }

    private static final BallType[] BALL_TYPES = BallType.values();

    /** Reads what {@link #write} wrote (the target is left as it is). */
    public void read(LogRecord r) {
        poseValid = r.getBool();
        xM = r.getDouble();
        yM = r.getDouble();
        thetaRad = r.getDouble();
        velocityValid = r.getBool();
        vxMps = r.getDouble();
        vyMps = r.getDouble();
        omegaRadPerS = r.getDouble();
        axMps2 = r.getDouble();
        ayMps2 = r.getDouble();
        alphaRadPerS2 = r.getDouble();
        covXX = r.getDouble();
        covXY = r.getDouble();
        covYY = r.getDouble();
        covTT = r.getDouble();
        velSdMps = r.getDouble();
        omegaSdRadPerS = r.getDouble();
        poseTrusted = r.getBool();
        headingSuspect = r.getBool();
        fixAgeS = r.getDouble();
        drivenSinceFixM = r.getDouble();
        turretValid = r.getBool();
        turretRad = r.getDouble();
        turretRateRadPerS = r.getDouble();
        turretZeroValid = r.getBool();
        turretLimitRoomRad = r.getDouble();
        turretAgeS = r.getDouble();
        hoodFeedbackValid = r.getBool();
        hoodRad = r.getDouble();
        hoodRateRadPerS = r.getDouble();
        hoodStallRelease = r.getBool();
        hoodAgeS = r.getDouble();
        wheelValid = r.getBool();
        wheelRadPerS = r.getDouble();
        wheelVarRel = r.getDouble();
        wheelAtReleaseRadPerS = r.getDouble();
        wheelAgeS = r.getDouble();
        liftKnown = r.getBool();
        liftM = r.getDouble();
        liftSpeedMps = r.getDouble();
        liftMoving = r.getBool();
        BallType p = r.getEnum(BALL_TYPES);
        piece = p == null ? BallType.UNKNOWN : p;
        ballStaged = r.getBool();
        gateKnown = r.getBool();
        gatePhaseRad = r.getDouble();
        gateRateRadPerS = r.getDouble();
        gateFault = r.getBool();
        hiveTiltCode = r.getInt();
        hiveMidTip = r.getBool();
        imuValid = r.getBool();
        pitchRad = r.getDouble();
        rollRad = r.getDouble();
        tiltRateRadPerS = r.getDouble();
        tiltRateWindowFull = r.getBool();
        imuFast = r.getBool();
        tiltUnknown = r.getBool();
        imuAgeS = r.getDouble();
        imuReadPeriodS = r.getDouble();
        tNowS = r.getDouble();
        readToWriteS = r.getDouble();
        pwmFrameS = r.getDouble();
        loopOverrun = r.getBool();
        ehLost = r.getBool();
        batteryValid = r.getBool();
        batteryV = r.getDouble();
        holdFire = r.getBool();
        matchPhaseCode = r.getInt();
        opModeKindCode = r.getInt();
        timeLeftS = r.getDouble();
        surfaceRebuilding = r.getBool();
        cellTagsVisible = r.getBool();
        camAimX = r.getDouble();
        camAimY = r.getDouble();
        camAimZ = r.getDouble();
        camCaptureS = r.getDouble();
        camAgeS = r.getDouble();
        missingBits = r.getInt();
    }
}
