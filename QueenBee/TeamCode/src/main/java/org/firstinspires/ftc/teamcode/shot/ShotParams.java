package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;

/** The shot model's values in SI units: constants, plus the live ones {@link #fill} reads. */
public final class ShotParams {
    public static final int STAGE_C2 = 2;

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
            "Shot.PRESET_NECTAR_WHEEL_RAD_PER_S",
            "Shot.SIGMA_WHEEL_REL",
            "Shot.SIGMA_MODEL_LAT_M",
            "Shot.SIGMA_MODEL_VERT_M"};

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
    public double feedDownMps = KickerFeed.noDragMps(false); // MEASURE
    public double feedRaisedMps = KickerFeed.noDragMps(true); // MEASURE
    /** Slower than this at the wheels, a small error in the throw leaves the ball short (m/s). */
    public double feedMinMps = 0.5; // MEASURE
    public double cmdToReleasePollenS = 0.15; // MEASURE
    public double cmdToReleaseNectarS = 0.15; // MEASURE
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
    /** Steepest shot off the CELL's axis, robot still: contact-simulated balls hold to 65 deg (70 deg: few fire). */
    public double approachLimitRad = 65.0 * DEG; // MEASURE
    /** The same while driving: past 55 deg the simulated moving shot misses more (0.82 made at 55 to 65 deg). */
    public double sotmApproachLimitRad = 55.0 * DEG; // MEASURE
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
    public double autoFireMinP = 0.70;
    public double autoFireKeepP = 0.65;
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
    public double hoodOnRad = 1.5 * DEG;
    public double volleyGapS = 0.5;
    public double tiltFireMaxRad = 5.0 * DEG;
    public double rockingMaxRadPerS = 0.3;
    public double imuStaleFactor = 1.5;
    public double liftMovingMps = 0.005;
    public double lowBatteryV = 10.5;
    public double verifyMaxAgeS = 0.060; // VERIFY
    public double sotmMaxSpeedMps = Double.parseDouble(System.getProperty("sotmV", "0.80"));
    public double sotmMaxRadialMps = Double.parseDouble(System.getProperty("sotmR", "0.60"));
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
    public double presetPollenHoodRad = 60.0 * DEG;
    public double presetNectarWheelRadPerS = 246.0;
    public double presetNectarHoodRad = 60.0 * DEG;
    /** The oldest mechanism reading the fire gate accepts (s). */
    public double mechMaxAgeS = 0.040;
    /** The MANUAL preset wheel-speed step (fraction per D-pad step). */
    public double presetStepFrac = 0.03;

    public ShotParams() {
    }

    /** The values with the live tunables as they are now. Allocates: not for the loop. */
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

    /** Reads the live values. The first call with a view binds it (setup); later calls are allocation-free. */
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
        sigmaWheelRel = v.getDouble(slots[12]);
        sigmaModelLatM = v.getDouble(slots[13]);
        sigmaModelVertM = v.getDouble(slots[14]);
    }

    public double cd(int piece) {
        return piece == NECTAR ? cdNectar : cdPollen;
    }

    public double clScale(int piece) {
        return piece == NECTAR ? clScaleNectar : clScalePollen;
    }

    public double massKg(int piece) {
        return piece == NECTAR ? massNectarKg : massPollenKg;
    }

    public double massSdKg(int piece) {
        return piece == NECTAR ? massSdNectarKg : massSdPollenKg;
    }

    public double diameterSdM(int piece) {
        return piece == NECTAR ? diameterSdNectarM : diameterSdPollenM;
    }

    public double inertiaFactor(int piece) {
        return piece == NECTAR ? inertiaFactorNectar : inertiaFactorPollen;
    }

    public double eta0(int piece) {
        return piece == NECTAR ? eta0Nectar : eta0Pollen;
    }

    public double eta1(int piece) {
        return piece == NECTAR ? eta1Nectar : eta1Pollen;
    }

    public double eta2(int piece) {
        return piece == NECTAR ? eta2Nectar : eta2Pollen;
    }

    public double eta3(int piece) {
        return piece == NECTAR ? eta3Nectar : eta3Pollen;
    }

    public double eta4(int piece) {
        return piece == NECTAR ? eta4Nectar : eta4Pollen;
    }

    public double spinEta(int piece) {
        return piece == NECTAR ? spinEtaNectar : spinEtaPollen;
    }

    /** rad. */
    public double dalphaRad(int piece) {
        return piece == NECTAR ? dalphaNectarRad : dalphaPollenRad;
    }

    /** s. */
    public double cmdToReleaseS(int piece) {
        return piece == NECTAR ? cmdToReleaseNectarS : cmdToReleasePollenS;
    }

    public double sigmaEtaRel(int piece) {
        return piece == NECTAR ? sigmaEtaRelNectar : sigmaEtaRelPollen;
    }

    /** The speed trim table for a piece and lift state. */
    public double[] trimV(int piece, boolean raised) {
        if (piece == NECTAR) {
            return raised ? trimVNectarRaised : trimVNectarDown;
        }
        return raised ? trimVPollenRaised : trimVPollenDown;
    }

    public double[] trimPsiRad(int piece, boolean raised) {
        if (piece == NECTAR) {
            return raised ? trimPsiNectarRaisedRad : trimPsiNectarDownRad;
        }
        return raised ? trimPsiPollenRaisedRad : trimPsiPollenDownRad;
    }

    /** The hood angle rounded to the command step. */
    public double snapHood(double hoodRad) {
        return snapHoodRad > 0.0 ? Math.rint(hoodRad / snapHoodRad) * snapHoodRad : hoodRad;
    }
}
