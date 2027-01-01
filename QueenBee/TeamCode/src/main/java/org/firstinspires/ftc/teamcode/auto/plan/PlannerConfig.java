package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The immutable planner settings a job carries to the worker, which never reads tunables. Meters, seconds. Only the hit
 * rates and the FLOWER pull vary (the sim, and the pull's bench-test gate); allocation happens only when one is built.
 */
public final class PlannerConfig {
    /** Search nodes per plan. */
    public static final int MAX_NODES = 600;
    /** From the tipping ball's landing to the first tag frame that sees the CELL move (s) [est]. */
    public static final double TIP_SEEN_LATENCY_S = 0.1;

    public final int maxDepth = 3;
    public final int maxCandidates = 6;
    public final int maxChanceSplits = 1;

    public final double rhoPtsPerS = 1.0;
    public final double commitBonusPts = 0.5;
    public final double kappaBank = 0.85;
    public final double kappaHold = 0.70;
    public final double swarmInsurancePts = 3.0;

    public final double tipThresholdEq = 8.0; // VERIFY
    public final double tipRampLowEq = 7.0; // VERIFY
    public final double nectarEq = 1.6667; // VERIFY
    public final double tipConfirmS = HiveModel.TIP_WAIT_S;
    /** Swing plus settle: the fire gate stays closed this long after the robot sees a TIP start. */
    public final double hiveTipWindowS = 2.1; // VERIFY
    public final double tipPauseP = 0.8;
    public final double lateTipReleaseS = 29.4; // VERIFY

    public final double timeP90Factor = 1.15; // MEASURE
    public final double parkMarginS = 1.0;
    public final double endStopMarginS = 0.3;
    public final double guardLeadS = 0.1;
    public final double parkSettleS = 0.3;
    public final double leaveClearM = 0.0508;

    public final double planTimeoutMs = 150.0;
    public final double replanMinIntervalS = 0.25;
    public final double stalePoseM = 0.1016;
    public final double poseJumpM = 0.0762;
    public final double arriveHoldS = 0.10;
    public final double noReplanM = 0.508;
    public final double shotRefuseS = 2.0; // the turret's first turn from its stop takes 1.4 s

    public final double partnerClaimAvail = 0.1;
    public final double autoSpillXMaxM = 1.5494;
    public final double p6RowXM = 0.116;
    public static final double P6_ROW_Y_M = 1.882;
    public final double p6RowYM = P6_ROW_Y_M;
    public final double p6RowHeadingRad = 0.0;
    public final int p6ParkSpot = 2;

    public final double pollenHit;
    public final double nectarHit;
    public final double onMoveHitFactor = 0.90; // MEASURE
    public final double gardenPick = 0.95;
    public final double flowerDrainAll = 0.90;
    public final double lanePick = 0.95;
    public final double spillPick = 0.75;
    public final double seenPick = 0.80;

    public final double flowerPullS;
    public final int pullsMaxAuto = 2;
    public final boolean flowerPullAllowed;
    /** The ENDGAME lob of a NECTAR into a FLOWER. */
    public final boolean flowerLobAllowed = false;
    public final double gardenSweepS = 2.0;
    public final double laneSweepMps = 0.6;
    public final double cadencePollenS = 0.35; // MEASURE
    public final double cadenceNectarS = 0.50; // MEASURE
    public final double spinupS = 0.5; // VERIFY
    public final double settleS = 0.15;
    public final double flightS = 0.45; // MEASURE

    public final double teleopHorizonS = 12.0;
    public final double yieldS = 1.0;
    public final double scanS = 0.8;

    private PlannerConfig(double pollenHit, double nectarHit, double flowerPullS, boolean flowerPullAllowed) {
        this.pollenHit = pollenHit;
        this.nectarHit = nectarHit;
        this.flowerPullS = flowerPullS;
        this.flowerPullAllowed = flowerPullAllowed;
    }

    /** The robot's values with FLOWER pulls allowed (tests and the desktop sim). */
    public static PlannerConfig defaults() {
        return robot(true);
    }

    /** The robot's values; under match lock a FLOWER pull also needs the recorded bench test. */
    public static PlannerConfig from(TuningView v) {
        if (v == null) {
            return defaults();
        }
        int bench = v.slotOf("Shovel.PULL_BENCH_PASSED", 0);
        return robot(!MatchLock.MATCH_LOCK || bench >= 0 && v.getBoolean(bench));
    }

    /** For the benchmark: a POLLEN hit rate (NECTAR 0.05 below it) and a FLOWER pull time (s). */
    public static PlannerConfig withRates(double pollenHit, double flowerPullS) {
        return new PlannerConfig(pollenHit, Math.max(0.0, pollenHit - 0.05), flowerPullS, true);
    }

    private static PlannerConfig robot(boolean pullAllowed) {
        return new PlannerConfig(0.85 /* MEASURE */, 0.80 /* MEASURE */, 3.1 /* VERIFY */, pullAllowed);
    }

    /** The post-TIP dead time from the tipping ball's landing to the fire gate opening again (s). */
    public double tipDeadS() {
        return TIP_SEEN_LATENCY_S + hiveTipWindowS;
    }

    /** From the tipping ball's release to the new up CELL being ready to shoot at (s). */
    public double cellReadyAfterReleaseS() {
        return flightS + tipDeadS();
    }

    /** The tip ramp's low end in thirds of a POLLEN (the fill table's bins). */
    public double rampLowThirds() {
        return tipRampLowEq * 3.0;
    }

    public double thresholdThirds() {
        return tipThresholdEq * 3.0;
    }

    /** A NECTAR's weight in thirds, rounded to the nearest bin. */
    public int nectarThirds() {
        return (int) StrictMath.round(nectarEq * 3.0);
    }
}
