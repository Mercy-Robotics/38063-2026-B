package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * Every tunable value the shot model, solver, check, aperture, fire gate, and trims read (SHOT-PHYSICS.md 19; M4-PLAN.md
 * 3.1, G14), in SI: the {@code Shot.*} tunables of the tuning view, one field each, degrees turned to radians (a
 * {@code _DEG} tunable becomes a {@code ...Rad} field, {@code _DEG_PER_S} becomes {@code ...RadPerS}). Loop code reads
 * these fields and never a tunable: {@code ShotStep} calls {@link #bind} once per tuning view (setup) and {@link #fill}
 * every loop after step 3 (allocation-free). {@link #defaults} is a snapshot of the committed values for tests and the
 * surface builder. Field names follow the tunable names; {@code ShotParamsTest} checks the mapping one by one.
 */
public final class ShotParams {
    /** Trim range bins (QbTuning.Shot.TRIM_BINS). */
    public static final int TRIM_BINS = 8;
    /** Piece index of the per-piece accessors. */
    public static final int POLLEN = 0;
    public static final int NECTAR = 1;

    private static final double DEG = Math.PI / 180.0;
    private static final int K_DOUBLE = 0;
    private static final int K_INT = 1;
    private static final int K_BOOL = 2;
    private static final int K_ANGLE = 3;

    /** Tunable names in fill order, their kinds, and lengths (1, or TRIM_BINS for a trim table). */
    private static final String[] NAMES = {
            "Shot.FLOWER_LOB_ENABLED",
            "Shot.LOB_BENCH_PASSED",
            "Shot.CAL_STAGE",
            "Shot.HAND_SHOT_IGNORES_FIX",
            "Shot.SURFACE_REBUILD_ENABLED",
            "Shot.CD_POLLEN",
            "Shot.CD_NECTAR",
            "Shot.CL_SCALE_POLLEN",
            "Shot.CL_SCALE_NECTAR",
            "Shot.SPIN_DECAY_TAU_S",
            "Shot.MASS_POLLEN_KG",
            "Shot.MASS_NECTAR_KG",
            "Shot.MASS_SD_POLLEN_KG",
            "Shot.MASS_SD_NECTAR_KG",
            "Shot.DIAMETER_SD_POLLEN_M",
            "Shot.DIAMETER_SD_NECTAR_M",
            "Shot.INERTIA_FACTOR_POLLEN",
            "Shot.INERTIA_FACTOR_NECTAR",
            "Shot.EVENT_ELEVATION_M",
            "Shot.EVENT_TEMP_C",
            "Shot.EVENT_G",
            "Shot.ETA0_POLLEN",
            "Shot.ETA0_NECTAR",
            "Shot.ETA1_POLLEN",
            "Shot.ETA1_NECTAR",
            "Shot.ETA2_POLLEN",
            "Shot.ETA2_NECTAR",
            "Shot.ETA3_POLLEN",
            "Shot.ETA3_NECTAR",
            "Shot.ETA4_POLLEN",
            "Shot.ETA4_NECTAR",
            "Shot.SPIN_ETA_POLLEN",
            "Shot.SPIN_ETA_NECTAR",
            "Shot.DALPHA_POLLEN_DEG",
            "Shot.DALPHA_NECTAR_DEG",
            "Shot.DPSI_DEG",
            "Shot.RELEASE_COMPRESSION_M",
            "Shot.FEED_DOWN_MPS",
            "Shot.FEED_RAISED_MPS",
            "Shot.CMD_TO_RELEASE_POLLEN_S",
            "Shot.CMD_TO_RELEASE_NECTAR_S",
            "Shot.SERVO_FRAME_S",
            "Shot.MOTOR_STALL_NM",
            "Shot.FLYWHEEL_DRAG_NM",
            "Shot.OBS_READ_TIME_SD_S",
            "Shot.OBS_HUB_VEL_SD_CPS",
            "Shot.OBS_SPEED_Q",
            "Shot.OBS_LOAD_Q",
            "Shot.WHEEL_MAX_FRAC",
            "Shot.WHEEL_AT_SPEED_REL",
            "Shot.AIM_BIAS_LONG_M",
            "Shot.BETA_MIN_DEG",
            "Shot.DESCENT_MIN_DEG",
            "Shot.DESCENT_MAX_DEG",
            "Shot.ARRIVE_MAX_MPS",
            "Shot.APPROACH_LIMIT_DEG",
            "Shot.LOB_DESCENT_MIN_DEG",
            "Shot.LOB_AIM_LONG_M",
            "Shot.LOB_SEAT_SD_M",
            "Shot.FLOWER_UNLOCK_MARGIN_S",
            "Shot.FLOWER_PATH_RADIUS_M",
            "Shot.FLOWER_PATH_Z_M",
            "Shot.SIGMA_POS_FIX_M",
            "Shot.SIGMA_POS_PER_M",
            "Shot.SIGMA_HEADING_DEG",
            "Shot.SIGMA_VEL_MPS",
            "Shot.SIGMA_VEL_REL",
            "Shot.SIGMA_ACC_MPS2",
            "Shot.SIGMA_ACC_REL",
            "Shot.SIGMA_TAU_S",
            "Shot.SIGMA_TURRET_DEG",
            "Shot.SIGMA_HOOD_DEG",
            "Shot.SIGMA_WHEEL_REL",
            "Shot.SIGMA_ETA_REL_POLLEN",
            "Shot.SIGMA_ETA_REL_NECTAR",
            "Shot.SIGMA_MODEL_LAT_M",
            "Shot.SIGMA_MODEL_VERT_M",
            "Shot.SIGMA_CAM_POS_M",
            "Shot.FIX_MAX_AGE_S",
            "Shot.FIX_FULL_AGE_S",
            "Shot.Q_POSE_DEGRADED",
            "Shot.AUTO_FIRE_MIN_CONF",
            "Shot.AUTO_FIRE_MIN_P",
            "Shot.AUTO_FIRE_KEEP_P",
            "Shot.AUTO_FIRE_LOOPS",
            "Shot.ASSIST_MIN_P",
            "Shot.AUTO_MIN_P",
            "Shot.AUTO_KEEP_DROP",
            "Shot.CAM_AIM_MIN_P",
            "Shot.CAM_AIM_MAX_AGE_S",
            "Shot.AIM_XCHECK_DEG",
            "Shot.AIM_XCHECK_RANGE_M",
            "Shot.TURRET_ON_ENTER_DEG",
            "Shot.TURRET_ON_STAY_DEG",
            "Shot.TURRET_CLAMP_MARGIN_DEG",
            "Shot.HOOD_ON_DEG",
            "Shot.VOLLEY_GAP_S",
            "Shot.TILT_FIRE_MAX_DEG",
            "Shot.ROCKING_MAX_RAD_PER_S",
            "Shot.ROCKING_WINDOW_S",
            "Shot.IMU_STALE_FACTOR",
            "Shot.LIFT_MOVING_MPS",
            "Shot.LOW_BATTERY_V",
            "Shot.VERIFY_MAX_AGE_S",
            "Shot.SOTM_MAX_SPEED_MPS",
            "Shot.SOTM_MAX_RADIAL_MPS",
            "Shot.SOTM_MAX_YAW_DEG_PER_S",
            "Shot.SOTM_MAX_ACCEL_MPS2",
            "Shot.SOTM_MAX_TURRET_RATE_FRAC",
            "Shot.SOTM_LEAD_DEADBAND_MPS",
            "Shot.SOTM_LEAD_DEADBAND_RAD_PER_S",
            "Shot.VEL_TAU_S",
            "Shot.HYSTERESIS_SCORE",
            "Shot.TIE_SCORE",
            "Shot.SNAP_HOOD_DEG",
            "Shot.SNAP_WHEEL_REL",
            "Shot.WARM_SPAN_DEG",
            "Shot.WARM_STEP_DEG",
            "Shot.COLD_COUNT",
            "Shot.POSE_JUMP_COLD_M",
            "Shot.RELEASE_TOL_M",
            "Shot.NUDGE_TAU_S",
            "Shot.NUDGE_RATE_V_REL",
            "Shot.NUDGE_RATE_PSI_DEG",
            "Shot.NUDGE_MAX_V_REL",
            "Shot.NUDGE_MAX_PSI_DEG",
            "Shot.LIFT_ADVICE_PERIOD",
            "Shot.TRIM_V_MAX_REL",
            "Shot.TRIM_PSI_MAX_DEG",
            "Shot.TRIM_RATE_V_REL",
            "Shot.TRIM_RATE_PSI_DEG",
            "Shot.TRIM_HUBER_SIGMA",
            "Shot.TRIM_V_POLLEN_DOWN",
            "Shot.TRIM_V_POLLEN_RAISED",
            "Shot.TRIM_V_NECTAR_DOWN",
            "Shot.TRIM_V_NECTAR_RAISED",
            "Shot.TRIM_PSI_POLLEN_DOWN_DEG",
            "Shot.TRIM_PSI_POLLEN_RAISED_DEG",
            "Shot.TRIM_PSI_NECTAR_DOWN_DEG",
            "Shot.TRIM_PSI_NECTAR_RAISED_DEG",
            "Shot.PRESET_POLLEN_WHEEL_RAD_PER_S",
            "Shot.PRESET_POLLEN_HOOD_DEG",
            "Shot.PRESET_NECTAR_WHEEL_RAD_PER_S",
            "Shot.PRESET_NECTAR_HOOD_DEG",
            "Shot.MECH_MAX_AGE_S",
            "Shot.PRESET_STEP_FRAC",
    };
    private static final int[] KINDS = {
            K_BOOL, K_BOOL, K_INT, K_BOOL, K_BOOL, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_ANGLE, K_ANGLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_ANGLE, K_ANGLE,
            K_DOUBLE, K_ANGLE, K_ANGLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_ANGLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_INT, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_ANGLE, K_DOUBLE, K_ANGLE, K_ANGLE, K_ANGLE, K_ANGLE,
            K_DOUBLE, K_ANGLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE,
            K_ANGLE, K_DOUBLE, K_ANGLE, K_ANGLE, K_INT, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_DOUBLE, K_ANGLE,
            K_INT, K_DOUBLE, K_ANGLE, K_DOUBLE, K_ANGLE, K_DOUBLE,
            K_DOUBLE, K_DOUBLE, K_DOUBLE, K_DOUBLE, K_ANGLE, K_ANGLE,
            K_ANGLE, K_ANGLE, K_DOUBLE, K_ANGLE, K_DOUBLE, K_ANGLE,
            K_DOUBLE, K_DOUBLE,
    };
    private static final int[] LENGTHS = {
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
            1, 1, TRIM_BINS, TRIM_BINS, TRIM_BINS, TRIM_BINS, TRIM_BINS, TRIM_BINS, TRIM_BINS, TRIM_BINS,
            1, 1, 1, 1, 1, 1,
    };

    private TuningView view;
    private int[] slots;
    /** Raw slot values of the last fill, in NAMES order (element by element). */
    private double[] raw;

    public boolean flowerLobEnabled;
    public boolean lobBenchPassed;
    public int calStage;
    public boolean handShotIgnoresFix;
    public boolean surfaceRebuildEnabled;
    public double cdPollen;
    public double cdNectar;
    public double clScalePollen;
    public double clScaleNectar;
    public double spinDecayTauS;
    public double massPollenKg;
    public double massNectarKg;
    public double massSdPollenKg;
    public double massSdNectarKg;
    public double diameterSdPollenM;
    public double diameterSdNectarM;
    public double inertiaFactorPollen;
    public double inertiaFactorNectar;
    public double eventElevationM;
    public double eventTempC;
    public double eventG;
    public double eta0Pollen;
    public double eta0Nectar;
    public double eta1Pollen;
    public double eta1Nectar;
    public double eta2Pollen;
    public double eta2Nectar;
    public double eta3Pollen;
    public double eta3Nectar;
    public double eta4Pollen;
    public double eta4Nectar;
    public double spinEtaPollen;
    public double spinEtaNectar;
    public double dalphaPollenRad;
    public double dalphaNectarRad;
    public double dpsiRad;
    public double releaseCompressionM;
    public double feedDownMps;
    public double feedRaisedMps;
    public double cmdToReleasePollenS;
    public double cmdToReleaseNectarS;
    public double servoFrameS;
    public double motorStallNm;
    public double flywheelDragNm;
    public double obsReadTimeSdS;
    public double obsHubVelSdCps;
    public double obsSpeedQ;
    public double obsLoadQ;
    public double wheelMaxFrac;
    public double wheelAtSpeedRel;
    public double aimBiasLongM;
    public double betaMinRad;
    public double descentMinRad;
    public double descentMaxRad;
    public double arriveMaxMps;
    public double approachLimitRad;
    public double lobDescentMinRad;
    public double lobAimLongM;
    public double lobSeatSdM;
    public double flowerUnlockMarginS;
    public double flowerPathRadiusM;
    public double flowerPathZM;
    public double sigmaPosFixM;
    public double sigmaPosPerM;
    public double sigmaHeadingRad;
    public double sigmaVelMps;
    public double sigmaVelRel;
    public double sigmaAccMps2;
    public double sigmaAccRel;
    public double sigmaTauS;
    public double sigmaTurretRad;
    public double sigmaHoodRad;
    public double sigmaWheelRel;
    public double sigmaEtaRelPollen;
    public double sigmaEtaRelNectar;
    public double sigmaModelLatM;
    public double sigmaModelVertM;
    public double sigmaCamPosM;
    public double fixMaxAgeS;
    public double fixFullAgeS;
    public double qPoseDegraded;
    public double autoFireMinConf;
    public double autoFireMinP;
    public double autoFireKeepP;
    public int autoFireLoops;
    public double assistMinP;
    public double autoMinP;
    public double autoKeepDrop;
    public double camAimMinP;
    public double camAimMaxAgeS;
    public double aimXcheckRad;
    public double aimXcheckRangeM;
    public double turretOnEnterRad;
    public double turretOnStayRad;
    public double turretClampMarginRad;
    public double hoodOnRad;
    public double volleyGapS;
    public double tiltFireMaxRad;
    public double rockingMaxRadPerS;
    public double rockingWindowS;
    public double imuStaleFactor;
    public double liftMovingMps;
    public double lowBatteryV;
    public double verifyMaxAgeS;
    public double sotmMaxSpeedMps;
    public double sotmMaxRadialMps;
    public double sotmMaxYawRadPerS;
    public double sotmMaxAccelMps2;
    public double sotmMaxTurretRateFrac;
    public double sotmLeadDeadbandMps;
    public double sotmLeadDeadbandRadPerS;
    public double velTauS;
    public double hysteresisScore;
    public double tieScore;
    public double snapHoodRad;
    public double snapWheelRel;
    public double warmSpanRad;
    public double warmStepRad;
    public int coldCount;
    public double poseJumpColdM;
    public double releaseTolM;
    public double nudgeTauS;
    public double nudgeRateVRel;
    public double nudgeRatePsiRad;
    public double nudgeMaxVRel;
    public double nudgeMaxPsiRad;
    public int liftAdvicePeriod;
    public double trimVMaxRel;
    public double trimPsiMaxRad;
    public double trimRateVRel;
    public double trimRatePsiRad;
    public double trimHuberSigma;
    public final double[] trimVPollenDown = new double[TRIM_BINS];
    public final double[] trimVPollenRaised = new double[TRIM_BINS];
    public final double[] trimVNectarDown = new double[TRIM_BINS];
    public final double[] trimVNectarRaised = new double[TRIM_BINS];
    public final double[] trimPsiPollenDownRad = new double[TRIM_BINS];
    public final double[] trimPsiPollenRaisedRad = new double[TRIM_BINS];
    public final double[] trimPsiNectarDownRad = new double[TRIM_BINS];
    public final double[] trimPsiNectarRaisedRad = new double[TRIM_BINS];
    public double presetPollenWheelRadPerS;
    public double presetPollenHoodRad;
    public double presetNectarWheelRadPerS;
    public double presetNectarHoodRad;
    /** The oldest mechanism reading the fire gate accepts (s; M4 handoff: CORE phase B moves {@code FireGate}'s read here). */
    public double mechMaxAgeS;
    /** The MANUAL preset wheel-speed step (fraction per D-pad step; {@code AimMachine}). */
    public double presetStepFrac;

    /** Unbound and zero; call {@link #bind} and {@link #fill}, or use {@link #defaults}. */
    public ShotParams() {
    }

    /** A snapshot of the committed tunables (tests, the surface builder, setup). Not for the loop path. */
    public static ShotParams defaults() {
        ShotParams p = new ShotParams();
        TuningShadow t = new TuningShadow();
        p.bind(t);
        p.fill(t);
        return p;
    }

    /**
     * Looks every slot up once (setup; allocates). Throws when a {@code Shot.*} tunable is missing from the view, so a
     * renamed tunable fails at INIT, never silently in a match.
     */
    public void bind(TuningView v) {
        int total = 0;
        for (int i = 0; i < NAMES.length; i++) {
            total += LENGTHS[i];
        }
        int[] s = new int[total];
        int k = 0;
        for (int i = 0; i < NAMES.length; i++) {
            for (int e = 0; e < LENGTHS[i]; e++) {
                int slot = v.slotOf(NAMES[i], e);
                if (slot < 0) {
                    throw new IllegalStateException("ShotParams: " + NAMES[i] + "[" + e + "] is missing from the tuning view");
                }
                s[k++] = slot;
            }
        }
        slots = s;
        raw = new double[total];
        view = v;
    }

    /** The view {@link #bind} used, or null. */
    public TuningView boundView() {
        return view;
    }

    /** Reads every value from {@code v} (bound by {@link #bind}, or binds it first: setup only). Allocation-free once bound. */
    public void fill(TuningView v) {
        if (v != view || slots == null) {
            bind(v);
        }
        int k = 0;
        for (int i = 0; i < NAMES.length; i++) {
            for (int e = 0; e < LENGTHS[i]; e++) {
                int slot = slots[k];
                switch (KINDS[i]) {
                    case K_INT:
                        raw[k] = v.getInt(slot);
                        break;
                    case K_BOOL:
                        raw[k] = v.getBoolean(slot) ? 1.0 : 0.0;
                        break;
                    case K_ANGLE:
                        raw[k] = v.getDouble(slot) * DEG;
                        break;
                    default:
                        raw[k] = v.getDouble(slot);
                }
                k++;
            }
        }
        k = 0;
        flowerLobEnabled = raw[k++] != 0.0;
        lobBenchPassed = raw[k++] != 0.0;
        calStage = (int) raw[k++];
        handShotIgnoresFix = raw[k++] != 0.0;
        surfaceRebuildEnabled = raw[k++] != 0.0;
        cdPollen = raw[k++];
        cdNectar = raw[k++];
        clScalePollen = raw[k++];
        clScaleNectar = raw[k++];
        spinDecayTauS = raw[k++];
        massPollenKg = raw[k++];
        massNectarKg = raw[k++];
        massSdPollenKg = raw[k++];
        massSdNectarKg = raw[k++];
        diameterSdPollenM = raw[k++];
        diameterSdNectarM = raw[k++];
        inertiaFactorPollen = raw[k++];
        inertiaFactorNectar = raw[k++];
        eventElevationM = raw[k++];
        eventTempC = raw[k++];
        eventG = raw[k++];
        eta0Pollen = raw[k++];
        eta0Nectar = raw[k++];
        eta1Pollen = raw[k++];
        eta1Nectar = raw[k++];
        eta2Pollen = raw[k++];
        eta2Nectar = raw[k++];
        eta3Pollen = raw[k++];
        eta3Nectar = raw[k++];
        eta4Pollen = raw[k++];
        eta4Nectar = raw[k++];
        spinEtaPollen = raw[k++];
        spinEtaNectar = raw[k++];
        dalphaPollenRad = raw[k++];
        dalphaNectarRad = raw[k++];
        dpsiRad = raw[k++];
        releaseCompressionM = raw[k++];
        feedDownMps = raw[k++];
        feedRaisedMps = raw[k++];
        cmdToReleasePollenS = raw[k++];
        cmdToReleaseNectarS = raw[k++];
        servoFrameS = raw[k++];
        motorStallNm = raw[k++];
        flywheelDragNm = raw[k++];
        obsReadTimeSdS = raw[k++];
        obsHubVelSdCps = raw[k++];
        obsSpeedQ = raw[k++];
        obsLoadQ = raw[k++];
        wheelMaxFrac = raw[k++];
        wheelAtSpeedRel = raw[k++];
        aimBiasLongM = raw[k++];
        betaMinRad = raw[k++];
        descentMinRad = raw[k++];
        descentMaxRad = raw[k++];
        arriveMaxMps = raw[k++];
        approachLimitRad = raw[k++];
        lobDescentMinRad = raw[k++];
        lobAimLongM = raw[k++];
        lobSeatSdM = raw[k++];
        flowerUnlockMarginS = raw[k++];
        flowerPathRadiusM = raw[k++];
        flowerPathZM = raw[k++];
        sigmaPosFixM = raw[k++];
        sigmaPosPerM = raw[k++];
        sigmaHeadingRad = raw[k++];
        sigmaVelMps = raw[k++];
        sigmaVelRel = raw[k++];
        sigmaAccMps2 = raw[k++];
        sigmaAccRel = raw[k++];
        sigmaTauS = raw[k++];
        sigmaTurretRad = raw[k++];
        sigmaHoodRad = raw[k++];
        sigmaWheelRel = raw[k++];
        sigmaEtaRelPollen = raw[k++];
        sigmaEtaRelNectar = raw[k++];
        sigmaModelLatM = raw[k++];
        sigmaModelVertM = raw[k++];
        sigmaCamPosM = raw[k++];
        fixMaxAgeS = raw[k++];
        fixFullAgeS = raw[k++];
        qPoseDegraded = raw[k++];
        autoFireMinConf = raw[k++];
        autoFireMinP = raw[k++];
        autoFireKeepP = raw[k++];
        autoFireLoops = (int) raw[k++];
        assistMinP = raw[k++];
        autoMinP = raw[k++];
        autoKeepDrop = raw[k++];
        camAimMinP = raw[k++];
        camAimMaxAgeS = raw[k++];
        aimXcheckRad = raw[k++];
        aimXcheckRangeM = raw[k++];
        turretOnEnterRad = raw[k++];
        turretOnStayRad = raw[k++];
        turretClampMarginRad = raw[k++];
        hoodOnRad = raw[k++];
        volleyGapS = raw[k++];
        tiltFireMaxRad = raw[k++];
        rockingMaxRadPerS = raw[k++];
        rockingWindowS = raw[k++];
        imuStaleFactor = raw[k++];
        liftMovingMps = raw[k++];
        lowBatteryV = raw[k++];
        verifyMaxAgeS = raw[k++];
        sotmMaxSpeedMps = raw[k++];
        sotmMaxRadialMps = raw[k++];
        sotmMaxYawRadPerS = raw[k++];
        sotmMaxAccelMps2 = raw[k++];
        sotmMaxTurretRateFrac = raw[k++];
        sotmLeadDeadbandMps = raw[k++];
        sotmLeadDeadbandRadPerS = raw[k++];
        velTauS = raw[k++];
        hysteresisScore = raw[k++];
        tieScore = raw[k++];
        snapHoodRad = raw[k++];
        snapWheelRel = raw[k++];
        warmSpanRad = raw[k++];
        warmStepRad = raw[k++];
        coldCount = (int) raw[k++];
        poseJumpColdM = raw[k++];
        releaseTolM = raw[k++];
        nudgeTauS = raw[k++];
        nudgeRateVRel = raw[k++];
        nudgeRatePsiRad = raw[k++];
        nudgeMaxVRel = raw[k++];
        nudgeMaxPsiRad = raw[k++];
        liftAdvicePeriod = (int) raw[k++];
        trimVMaxRel = raw[k++];
        trimPsiMaxRad = raw[k++];
        trimRateVRel = raw[k++];
        trimRatePsiRad = raw[k++];
        trimHuberSigma = raw[k++];
        for (int e = 0; e < TRIM_BINS; e++) {
            trimVPollenDown[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimVPollenRaised[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimVNectarDown[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimVNectarRaised[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimPsiPollenDownRad[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimPsiPollenRaisedRad[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimPsiNectarDownRad[e] = raw[k++];
        }
        for (int e = 0; e < TRIM_BINS; e++) {
            trimPsiNectarRaisedRad[e] = raw[k++];
        }
        presetPollenWheelRadPerS = raw[k++];
        presetPollenHoodRad = raw[k++];
        presetNectarWheelRadPerS = raw[k++];
        presetNectarHoodRad = raw[k++];
        mechMaxAgeS = raw[k++];
        presetStepFrac = raw[k++];
    }

    /** Copies every value of {@code o} (not its binding). */
    public void copyFrom(ShotParams o) {
        flowerLobEnabled = o.flowerLobEnabled;
        lobBenchPassed = o.lobBenchPassed;
        calStage = o.calStage;
        handShotIgnoresFix = o.handShotIgnoresFix;
        surfaceRebuildEnabled = o.surfaceRebuildEnabled;
        cdPollen = o.cdPollen;
        cdNectar = o.cdNectar;
        clScalePollen = o.clScalePollen;
        clScaleNectar = o.clScaleNectar;
        spinDecayTauS = o.spinDecayTauS;
        massPollenKg = o.massPollenKg;
        massNectarKg = o.massNectarKg;
        massSdPollenKg = o.massSdPollenKg;
        massSdNectarKg = o.massSdNectarKg;
        diameterSdPollenM = o.diameterSdPollenM;
        diameterSdNectarM = o.diameterSdNectarM;
        inertiaFactorPollen = o.inertiaFactorPollen;
        inertiaFactorNectar = o.inertiaFactorNectar;
        eventElevationM = o.eventElevationM;
        eventTempC = o.eventTempC;
        eventG = o.eventG;
        eta0Pollen = o.eta0Pollen;
        eta0Nectar = o.eta0Nectar;
        eta1Pollen = o.eta1Pollen;
        eta1Nectar = o.eta1Nectar;
        eta2Pollen = o.eta2Pollen;
        eta2Nectar = o.eta2Nectar;
        eta3Pollen = o.eta3Pollen;
        eta3Nectar = o.eta3Nectar;
        eta4Pollen = o.eta4Pollen;
        eta4Nectar = o.eta4Nectar;
        spinEtaPollen = o.spinEtaPollen;
        spinEtaNectar = o.spinEtaNectar;
        dalphaPollenRad = o.dalphaPollenRad;
        dalphaNectarRad = o.dalphaNectarRad;
        dpsiRad = o.dpsiRad;
        releaseCompressionM = o.releaseCompressionM;
        feedDownMps = o.feedDownMps;
        feedRaisedMps = o.feedRaisedMps;
        cmdToReleasePollenS = o.cmdToReleasePollenS;
        cmdToReleaseNectarS = o.cmdToReleaseNectarS;
        servoFrameS = o.servoFrameS;
        motorStallNm = o.motorStallNm;
        flywheelDragNm = o.flywheelDragNm;
        obsReadTimeSdS = o.obsReadTimeSdS;
        obsHubVelSdCps = o.obsHubVelSdCps;
        obsSpeedQ = o.obsSpeedQ;
        obsLoadQ = o.obsLoadQ;
        wheelMaxFrac = o.wheelMaxFrac;
        wheelAtSpeedRel = o.wheelAtSpeedRel;
        aimBiasLongM = o.aimBiasLongM;
        betaMinRad = o.betaMinRad;
        descentMinRad = o.descentMinRad;
        descentMaxRad = o.descentMaxRad;
        arriveMaxMps = o.arriveMaxMps;
        approachLimitRad = o.approachLimitRad;
        lobDescentMinRad = o.lobDescentMinRad;
        lobAimLongM = o.lobAimLongM;
        lobSeatSdM = o.lobSeatSdM;
        flowerUnlockMarginS = o.flowerUnlockMarginS;
        flowerPathRadiusM = o.flowerPathRadiusM;
        flowerPathZM = o.flowerPathZM;
        sigmaPosFixM = o.sigmaPosFixM;
        sigmaPosPerM = o.sigmaPosPerM;
        sigmaHeadingRad = o.sigmaHeadingRad;
        sigmaVelMps = o.sigmaVelMps;
        sigmaVelRel = o.sigmaVelRel;
        sigmaAccMps2 = o.sigmaAccMps2;
        sigmaAccRel = o.sigmaAccRel;
        sigmaTauS = o.sigmaTauS;
        sigmaTurretRad = o.sigmaTurretRad;
        sigmaHoodRad = o.sigmaHoodRad;
        sigmaWheelRel = o.sigmaWheelRel;
        sigmaEtaRelPollen = o.sigmaEtaRelPollen;
        sigmaEtaRelNectar = o.sigmaEtaRelNectar;
        sigmaModelLatM = o.sigmaModelLatM;
        sigmaModelVertM = o.sigmaModelVertM;
        sigmaCamPosM = o.sigmaCamPosM;
        fixMaxAgeS = o.fixMaxAgeS;
        fixFullAgeS = o.fixFullAgeS;
        qPoseDegraded = o.qPoseDegraded;
        autoFireMinConf = o.autoFireMinConf;
        autoFireMinP = o.autoFireMinP;
        autoFireKeepP = o.autoFireKeepP;
        autoFireLoops = o.autoFireLoops;
        assistMinP = o.assistMinP;
        autoMinP = o.autoMinP;
        autoKeepDrop = o.autoKeepDrop;
        camAimMinP = o.camAimMinP;
        camAimMaxAgeS = o.camAimMaxAgeS;
        aimXcheckRad = o.aimXcheckRad;
        aimXcheckRangeM = o.aimXcheckRangeM;
        turretOnEnterRad = o.turretOnEnterRad;
        turretOnStayRad = o.turretOnStayRad;
        turretClampMarginRad = o.turretClampMarginRad;
        hoodOnRad = o.hoodOnRad;
        volleyGapS = o.volleyGapS;
        tiltFireMaxRad = o.tiltFireMaxRad;
        rockingMaxRadPerS = o.rockingMaxRadPerS;
        rockingWindowS = o.rockingWindowS;
        imuStaleFactor = o.imuStaleFactor;
        liftMovingMps = o.liftMovingMps;
        lowBatteryV = o.lowBatteryV;
        verifyMaxAgeS = o.verifyMaxAgeS;
        sotmMaxSpeedMps = o.sotmMaxSpeedMps;
        sotmMaxRadialMps = o.sotmMaxRadialMps;
        sotmMaxYawRadPerS = o.sotmMaxYawRadPerS;
        sotmMaxAccelMps2 = o.sotmMaxAccelMps2;
        sotmMaxTurretRateFrac = o.sotmMaxTurretRateFrac;
        sotmLeadDeadbandMps = o.sotmLeadDeadbandMps;
        sotmLeadDeadbandRadPerS = o.sotmLeadDeadbandRadPerS;
        velTauS = o.velTauS;
        hysteresisScore = o.hysteresisScore;
        tieScore = o.tieScore;
        snapHoodRad = o.snapHoodRad;
        snapWheelRel = o.snapWheelRel;
        warmSpanRad = o.warmSpanRad;
        warmStepRad = o.warmStepRad;
        coldCount = o.coldCount;
        poseJumpColdM = o.poseJumpColdM;
        releaseTolM = o.releaseTolM;
        nudgeTauS = o.nudgeTauS;
        nudgeRateVRel = o.nudgeRateVRel;
        nudgeRatePsiRad = o.nudgeRatePsiRad;
        nudgeMaxVRel = o.nudgeMaxVRel;
        nudgeMaxPsiRad = o.nudgeMaxPsiRad;
        liftAdvicePeriod = o.liftAdvicePeriod;
        trimVMaxRel = o.trimVMaxRel;
        trimPsiMaxRad = o.trimPsiMaxRad;
        trimRateVRel = o.trimRateVRel;
        trimRatePsiRad = o.trimRatePsiRad;
        trimHuberSigma = o.trimHuberSigma;
        System.arraycopy(o.trimVPollenDown, 0, trimVPollenDown, 0, TRIM_BINS);
        System.arraycopy(o.trimVPollenRaised, 0, trimVPollenRaised, 0, TRIM_BINS);
        System.arraycopy(o.trimVNectarDown, 0, trimVNectarDown, 0, TRIM_BINS);
        System.arraycopy(o.trimVNectarRaised, 0, trimVNectarRaised, 0, TRIM_BINS);
        System.arraycopy(o.trimPsiPollenDownRad, 0, trimPsiPollenDownRad, 0, TRIM_BINS);
        System.arraycopy(o.trimPsiPollenRaisedRad, 0, trimPsiPollenRaisedRad, 0, TRIM_BINS);
        System.arraycopy(o.trimPsiNectarDownRad, 0, trimPsiNectarDownRad, 0, TRIM_BINS);
        System.arraycopy(o.trimPsiNectarRaisedRad, 0, trimPsiNectarRaisedRad, 0, TRIM_BINS);
        presetPollenWheelRadPerS = o.presetPollenWheelRadPerS;
        presetPollenHoodRad = o.presetPollenHoodRad;
        presetNectarWheelRadPerS = o.presetNectarWheelRadPerS;
        presetNectarHoodRad = o.presetNectarHoodRad;
        mechMaxAgeS = o.mechMaxAgeS;
        presetStepFrac = o.presetStepFrac;
    }

    /** Drag coefficient. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double cd(int piece) {
        return piece == NECTAR ? cdNectar : cdPollen;
    }

    /** Magnus lift scale. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double clScale(int piece) {
        return piece == NECTAR ? clScaleNectar : clScalePollen;
    }

    /** Mass (kg). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double massKg(int piece) {
        return piece == NECTAR ? massNectarKg : massPollenKg;
    }

    /** Mass spread (kg). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double massSdKg(int piece) {
        return piece == NECTAR ? massSdNectarKg : massSdPollenKg;
    }

    /** Diameter spread (m). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double diameterSdM(int piece) {
        return piece == NECTAR ? diameterSdNectarM : diameterSdPollenM;
    }

    /** Inertia over m r^2. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double inertiaFactor(int piece) {
        return piece == NECTAR ? inertiaFactorNectar : inertiaFactorPollen;
    }

    /** eta0. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double eta0(int piece) {
        return piece == NECTAR ? eta0Nectar : eta0Pollen;
    }

    /** eta1. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double eta1(int piece) {
        return piece == NECTAR ? eta1Nectar : eta1Pollen;
    }

    /** eta2. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double eta2(int piece) {
        return piece == NECTAR ? eta2Nectar : eta2Pollen;
    }

    /** eta3. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double eta3(int piece) {
        return piece == NECTAR ? eta3Nectar : eta3Pollen;
    }

    /** eta4. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double eta4(int piece) {
        return piece == NECTAR ? eta4Nectar : eta4Pollen;
    }

    /** Spin eta. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double spinEta(int piece) {
        return piece == NECTAR ? spinEtaNectar : spinEtaPollen;
    }

    /** Launch-angle offset (rad). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double dalphaRad(int piece) {
        return piece == NECTAR ? dalphaNectarRad : dalphaPollenRad;
    }

    /** Gate command to release (s). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double cmdToReleaseS(int piece) {
        return piece == NECTAR ? cmdToReleaseNectarS : cmdToReleasePollenS;
    }

    /** Ball-to-ball exit speed spread. {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double sigmaEtaRel(int piece) {
        return piece == NECTAR ? sigmaEtaRelNectar : sigmaEtaRelPollen;
    }

    /** Hand-shot wheel speed (rad/s). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double presetWheelRadPerS(int piece) {
        return piece == NECTAR ? presetNectarWheelRadPerS : presetPollenWheelRadPerS;
    }

    /** Hand-shot hood angle (rad). {@code piece}: {@link #POLLEN} or {@link #NECTAR}. */
    public double presetHoodRad(int piece) {
        return piece == NECTAR ? presetNectarHoodRad : presetPollenHoodRad;
    }

    /** The speed trim table for a piece and lift state. */
    public double[] trimV(int piece, boolean raised) {
        if (piece == NECTAR) {
            return raised ? trimVNectarRaised : trimVNectarDown;
        }
        return raised ? trimVPollenRaised : trimVPollenDown;
    }

    /** The azimuth trim table (rad) for a piece and lift state. */
    public double[] trimPsiRad(int piece, boolean raised) {
        if (piece == NECTAR) {
            return raised ? trimPsiNectarRaisedRad : trimPsiNectarDownRad;
        }
        return raised ? trimPsiPollenRaisedRad : trimPsiPollenDownRad;
    }

    /** The number of {@code Shot.*} tunables this class reads (ShotParamsTest). */
    public static int tunableCount() {
        return NAMES.length;
    }

    /** The i-th tunable name ("Shot.NAME"; ShotParamsTest). */
    public static String tunableName(int i) {
        return NAMES[i];
    }
}
