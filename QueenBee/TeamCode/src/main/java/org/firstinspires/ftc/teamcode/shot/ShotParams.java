package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * Every tunable value the shot model, solver, check, aperture, fire gate, and trims read, in SI: the {@code Shot.*} tunables of the tuning view, one field each, degrees turned to radians (a
 * {@code _DEG} tunable becomes a {@code ...Rad} field, {@code _DEG_PER_S} becomes {@code ...RadPerS}). Loop code reads
 * these fields and never a tunable: {@code ShotStep} calls {@link #bind} once per tuning view (setup) and {@link #fill}
 * every loop after step 3 (allocation-free). {@link #defaults} is a snapshot of the committed values for tests and the
 * surface builder. Field names follow the tunable names; {@code ShotParamsTest} checks the mapping one by one.
 */
public final class ShotParams {
    public static final int STAGE_C2 = 2;

    /** Trim range bins (QbTuning.Shot.TRIM_BINS). */
    public static final int TRIM_BINS = 8;
    /** Piece index of the per-piece accessors. */
    public static final int POLLEN = 0;
    public static final int NECTAR = 1;

    private static final double DEG = Math.PI / 180.0;
    /** The live tunables, in {@link #fill} order. */
    private static final String[] NAMES = {
            "Shot.CAL_STAGE",
            "Shot.ETA0_POLLEN",
            "Shot.ETA0_NECTAR",
            "Shot.DALPHA_POLLEN_DEG",
            "Shot.DALPHA_NECTAR_DEG",
            "Shot.DPSI_DEG",
            "Shot.CMD_TO_RELEASE_POLLEN_S",
            "Shot.CMD_TO_RELEASE_NECTAR_S",
            "Shot.AUTO_FIRE_MIN_P",
            "Shot.PRESET_POLLEN_WHEEL_RAD_PER_S",
            "Shot.PRESET_HOOD_DEG",
            "Shot.PRESET_NECTAR_WHEEL_RAD_PER_S"};

    private TuningView view;
    private final int[] slots = new int[NAMES.length];

    public boolean flowerLobEnabled = true;
    public boolean lobBenchPassed = false; // MEASURE
    public int calStage = 0; // MEASURE
    public boolean handShotIgnoresFix = false;
    public boolean surfaceRebuildEnabled = true;
    public double cdPollen = 0.50; // MEASURE
    public double cdNectar = 0.50; // MEASURE
    public double clScalePollen = 0.0; // MEASURE
    public double clScaleNectar = 0.0; // MEASURE
    public double spinDecayTauS = 0.0; // MEASURE
    public double massPollenKg = 0.025; // MEASURE
    public double massNectarKg = 0.043; // MEASURE
    public double massSdPollenKg = 0.001; // MEASURE
    public double massSdNectarKg = 0.001; // MEASURE
    public double diameterSdPollenM = 0.0005; // MEASURE
    public double diameterSdNectarM = 0.0005; // MEASURE
    public double inertiaFactorPollen = 0.635; // VERIFY
    public double inertiaFactorNectar = 0.641; // VERIFY
    public double eventElevationM = 0.0; // MEASURE
    public double eventTempC = 20.0; // MEASURE
    public double eventG = 9.80665; // MEASURE
    public double eta0Pollen = 0.758; // MEASURE
    public double eta0Nectar = 0.730; // MEASURE
    public double eta1Pollen = 0.0; // MEASURE
    public double eta1Nectar = 0.0; // MEASURE
    public double eta2Pollen = 0.012; // MEASURE
    public double eta2Nectar = 0.019; // MEASURE
    public double eta3Pollen = 0.0; // MEASURE
    public double eta3Nectar = 0.0; // MEASURE
    public double eta4Pollen = 0.0; // MEASURE
    public double eta4Nectar = 0.0; // MEASURE
    public double spinEtaPollen = 0.842; // MEASURE
    public double spinEtaNectar = 0.811; // MEASURE
    public double dalphaPollenRad = 0.0 * DEG; // MEASURE
    public double dalphaNectarRad = 0.0 * DEG; // MEASURE
    public double dpsiRad = 0.0 * DEG; // MEASURE
    public double releaseCompressionM = 0.003; // MEASURE
    public double feedDownMps = 3.9; // MEASURE
    public double feedRaisedMps = 3.5; // MEASURE
    public double cmdToReleasePollenS = 0.12; // MEASURE
    public double cmdToReleaseNectarS = 0.12; // MEASURE
    public double servoFrameS = 0.020; // VERIFY
    public double motorStallNm = 0.144; // VERIFY
    public double flywheelDragNm = 0.015; // MEASURE
    public double obsReadTimeSdS = 0.001; // MEASURE
    public double obsHubVelSdCps = 20.0; // MEASURE
    public double obsSpeedQ = 20.0;
    public double obsLoadQ = 0.5;
    public double wheelMaxFrac = 0.90;
    public double wheelAtSpeedRel = 0.02;
    public double aimBiasLongM = 0.010;
    public double betaMinRad = 35.0 * DEG;
    public double descentMinRad = 20.0 * DEG;
    public double descentMaxRad = 65.0 * DEG;
    public double arriveMaxMps = 5.5;
    public double approachLimitRad = 55.0 * DEG;
    public double lobDescentMinRad = 78.0 * DEG;
    public double lobAimLongM = 0.0075; // VERIFY
    public double lobSeatSdM = 0.002; // VERIFY
    public double flowerUnlockMarginS = 1.0;
    public double flowerPathRadiusM = 0.15;
    public double flowerPathZM = 0.70;
    public double sigmaPosFixM = 0.025;
    public double sigmaPosPerM = 0.01;
    public double sigmaHeadingRad = 0.5 * DEG;
    public double sigmaVelMps = 0.02;
    public double sigmaVelRel = 0.03;
    public double sigmaAccMps2 = 0.3;
    public double sigmaAccRel = 0.10;
    public double sigmaTauS = 0.008; // MEASURE
    public double sigmaTurretRad = 0.3 * DEG; // MEASURE
    public double sigmaHoodRad = 0.5 * DEG; // MEASURE
    public double sigmaWheelRel = 0.01; // MEASURE
    public double sigmaEtaRelPollen = 0.01; // MEASURE
    public double sigmaEtaRelNectar = 0.01; // MEASURE
    public double sigmaModelLatM = 0.020; // MEASURE
    public double sigmaModelVertM = 0.030; // MEASURE
    public double sigmaCamPosM = 0.030; // MEASURE
    public double fixMaxAgeS = 1.5;
    public double fixFullAgeS = 0.5;
    public double qPoseDegraded = 0.7;
    public double autoFireMinConf = 85.0;
    public double autoFireMinP = 0.80;
    public double autoFireKeepP = 0.75;
    public int autoFireLoops = 2;
    public double assistMinP = 0.50;
    public double autoMinP = 0.75;
    public double autoKeepDrop = 0.05;
    public double camAimMinP = 0.90;
    public double camAimMaxAgeS = 0.15;
    public double aimXcheckRad = 1.5 * DEG;
    public double aimXcheckRangeM = 0.10;
    public double turretOnEnterRad = 1.0 * DEG;
    public double turretOnStayRad = 1.5 * DEG;
    public double turretClampMarginRad = 2.0 * DEG;
    public double hoodOnRad = 0.8 * DEG;
    public double volleyGapS = 0.5;
    public double tiltFireMaxRad = 5.0 * DEG;
    public double rockingMaxRadPerS = 0.3;
    public double rockingWindowS = 0.3;
    public double imuStaleFactor = 1.5;
    public double liftMovingMps = 0.005;
    public double lowBatteryV = 10.5;
    public double verifyMaxAgeS = 0.060; // VERIFY
    public double sotmMaxSpeedMps = 0.50;
    public double sotmMaxRadialMps = 0.30;
    public double sotmMaxYawRadPerS = 60.0 * DEG;
    public double sotmMaxAccelMps2 = 1.0;
    public double sotmMaxTurretRateFrac = 0.6;
    public double sotmLeadDeadbandMps = 0.02; // MEASURE
    public double sotmLeadDeadbandRadPerS = 0.02; // MEASURE
    public double velTauS = 0.03;
    public double hysteresisScore = 0.10;
    public double tieScore = 0.02;
    public double snapHoodRad = 0.2 * DEG;
    public double snapWheelRel = 0.002;
    public double warmSpanRad = 1.5 * DEG;
    public double warmStepRad = 0.5 * DEG;
    public int coldCount = 16;
    public double poseJumpColdM = 0.10;
    public double releaseTolM = 0.001;
    public double nudgeTauS = 0.15;
    public double nudgeRateVRel = 0.001;
    public double nudgeRatePsiRad = 0.05 * DEG;
    public double nudgeMaxVRel = 0.015;
    public double nudgeMaxPsiRad = 0.5 * DEG;
    public int liftAdvicePeriod = 8;
    public double trimVMaxRel = 0.03;
    public double trimPsiMaxRad = 1.5 * DEG;
    public double trimRateVRel = 0.005;
    public double trimRatePsiRad = 0.2 * DEG;
    public double trimHuberSigma = 2.0;
    public final double[] trimVPollenDown = new double[TRIM_BINS];
    public final double[] trimVPollenRaised = new double[TRIM_BINS];
    public final double[] trimVNectarDown = new double[TRIM_BINS];
    public final double[] trimVNectarRaised = new double[TRIM_BINS];
    public final double[] trimPsiPollenDownRad = new double[TRIM_BINS];
    public final double[] trimPsiPollenRaisedRad = new double[TRIM_BINS];
    public final double[] trimPsiNectarDownRad = new double[TRIM_BINS];
    public final double[] trimPsiNectarRaisedRad = new double[TRIM_BINS];
    public double presetPollenWheelRadPerS = 237.0;
    public double presetPollenHoodRad = 55.0 * DEG;
    public double presetNectarWheelRadPerS = 246.0;
    public double presetNectarHoodRad = 55.0 * DEG;
    /** The oldest mechanism reading the fire gate accepts (s; M4 handoff: CORE phase B moves {@code FireGate}'s read here). */
    public double mechMaxAgeS = 0.040;
    /** The MANUAL preset wheel-speed step (fraction per D-pad step; {@code AimMachine}). */
    public double presetStepFrac = 0.03;

    /** The constant values; {@link #fill} adds the live ones. */
    public ShotParams() {
    }

    /** The values with the live tunables as they are now (tests, the surface builder, setup). Not for the loop path. */
    public static ShotParams defaults() {
        ShotParams p = new ShotParams();
        p.fill(new TuningShadow());
        return p;
    }

    /** Looks the live slots up (setup). Throws when one is missing, so a renamed tunable fails at INIT. */
    public void bind(TuningView v) {
        for (int i = 0; i < NAMES.length; i++) {
            slots[i] = v.slotOf(NAMES[i], 0);
            if (slots[i] < 0) {
                throw new IllegalStateException("ShotParams: " + NAMES[i] + " is missing from the tuning view");
            }
        }
        view = v;
    }

    /** The view {@link #bind} used, or null. */
    public TuningView boundView() {
        return view;
    }

    /** Reads the live values from {@code v} (binds it first if needed: setup only). Allocation-free once bound. */
    public void fill(TuningView v) {
        if (v != view) {
            bind(v);
        }
        calStage = v.getInt(slots[0]);
        eta0Pollen = v.getDouble(slots[1]);
        eta0Nectar = v.getDouble(slots[2]);
        dalphaPollenRad = v.getDouble(slots[3]) * DEG;
        dalphaNectarRad = v.getDouble(slots[4]) * DEG;
        dpsiRad = v.getDouble(slots[5]) * DEG;
        cmdToReleasePollenS = v.getDouble(slots[6]);
        cmdToReleaseNectarS = v.getDouble(slots[7]);
        autoFireMinP = v.getDouble(slots[8]);
        presetPollenWheelRadPerS = v.getDouble(slots[9]);
        presetPollenHoodRad = v.getDouble(slots[10]) * DEG;
        presetNectarWheelRadPerS = v.getDouble(slots[11]);
        presetNectarHoodRad = v.getDouble(slots[10]) * DEG;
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
}
