package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The immutable planner settings a job carries (AUTO-PLANNER.md 4.1: the worker never reads tunables). Rebuilt on the
 * main thread only when a {@code QbTuning.Planner} value changes, handed over by reference with the job. Holds every
 * {@code QbTuning.Planner} value (AUTO-PLANNER.md 19, AUTONOMY.md 6), the success rates of AUTO-PLANNER.md 7.3 that are
 * not tunables, the mechanism times of 8.6, and the FLOWER pull gates. Lengths in meters, times in seconds.
 * <p>
 * Built by {@link #from} (the step-3 tuning view), {@link #defaults()} (the QbTuning start values through a fresh
 * view), or a {@link Builder} (tests and the benchmark, which set the hit rate and the pull time). Allocation happens
 * only when a config is built.
 */
public final class PlannerConfig {
    // ---- search
    public final int maxDepth;
    public final int maxCandidates;
    public final int maxChanceSplits;
    public final int maxNodes;
    // ---- value
    public final double rhoPtsPerS;
    public final double commitBonusPts;
    public final double kappaBank;
    public final double kappaHold;
    public final double swarmInsurancePts;
    // ---- tip model
    public final double tipThresholdEq;
    public final double tipRampLowEq;
    public final double nectarEq;
    public final double tipConfirmS;
    /**
     * The robot's HIVE mid-tip window ({@code Loc.HIVE_TIP_WINDOW_S}, swing plus settle): the fire gate holds
     * {@code HIVE_TIPPING} this long after the window opens. With {@link #TIP_SEEN_LATENCY_S} it is the one post-TIP
     * dead time the planner and the AUTO sim use ({@link #tipDeadS}).
     */
    public final double hiveTipWindowS;
    public final double tipPauseP;
    public final double lateTipReleaseS;
    // ---- deadlines
    public final double timeP90Factor;
    public final double parkMarginS;
    public final double endStopMarginS;
    public final double guardLeadS;
    public final double parkSettleS;
    public final double leaveClearM;
    // ---- plan use and triggers
    public final double planTimeoutMs;
    public final double replanMinIntervalS;
    public final double stalePoseM;
    public final double poseJumpM;
    public final double arriveHoldS;
    public final double noReplanM;
    public final double shotRefuseS;
    // ---- sources and partner
    public final double partnerClaimAvail;
    public final double autoSpillXMaxM;
    public final double flowerUnlockMarginS;
    public final double p6RowXM;
    public final double p6RowYM;
    public final double p6RowHeadingRad;
    public final double p6HoldUntilS;
    public final int p6ParkSpot;
    // ---- rates (AUTO-PLANNER.md 7.3)
    public final double pollenHit;
    public final double nectarHit;
    public final double onMoveHitFactor;
    public final double gardenPick;
    public final double gardenCornerPick;
    public final double flowerDrainAll;
    public final double lanePick;
    public final double spillPick;
    public final double seenPick;
    // ---- mechanism times (AUTO-PLANNER.md 8.6)
    public final double flowerPullS;
    public final int pullsMaxAuto;
    public final boolean flowerPullAllowed;
    /** The FLOWER NECTAR lob's gate (ENDGAME only; the policy's details stay local). */
    public final boolean flowerLobAllowed;
    public final double gardenSweepS;
    public final double gardenCornerS;
    public final double laneSweepMps;
    public final double cadencePollenS;
    public final double cadenceNectarS;
    public final double spinupS;
    public final double settleS;
    public final double flightS;
    // ---- TeleOp and endgame (AUTONOMY.md 6.2 to 6.4)
    public final double teleopHorizonS;
    public final double endgameS;
    public final double yieldS;
    public final double scanS;

    /** The original skeleton signature (the remaining values take their QbTuning start values). */
    public PlannerConfig(int maxDepth, int maxCandidates, int maxChanceSplits, double rhoPtsPerS, double commitBonusPts,
                         double planTimeoutMs, double replanMinIntervalS, double lateTipReleaseS,
                         double teleopHorizonS) {
        this(new Builder().maxDepth(maxDepth).maxCandidates(maxCandidates).maxChanceSplits(maxChanceSplits)
                .rho(rhoPtsPerS).commitBonus(commitBonusPts).planTimeoutMs(planTimeoutMs)
                .replanMinInterval(replanMinIntervalS).lateTipRelease(lateTipReleaseS).teleopHorizon(teleopHorizonS));
    }

    private PlannerConfig(Builder b) {
        maxDepth = clampInt(b.maxDepth, 1, 4);
        maxCandidates = clampInt(b.maxCandidates, 1, TaskMenu.MAX_MENU);
        maxChanceSplits = clampInt(b.maxChanceSplits, 0, 2);
        maxNodes = QbTuning.Planner.MAX_NODES;
        rhoPtsPerS = b.rho;
        commitBonusPts = b.commitBonus;
        kappaBank = b.kappaBank;
        kappaHold = b.kappaHold;
        swarmInsurancePts = b.swarmInsurance;
        tipThresholdEq = b.tipThresholdEq;
        tipRampLowEq = Math.min(b.tipRampLowEq, b.tipThresholdEq);
        nectarEq = b.nectarEq;
        tipConfirmS = b.tipConfirmS;
        hiveTipWindowS = Math.max(0.0, b.hiveTipWindowS);
        tipPauseP = b.tipPauseP;
        lateTipReleaseS = b.lateTipReleaseS;
        timeP90Factor = Math.max(1.0, b.timeP90Factor);
        parkMarginS = b.parkMarginS;
        endStopMarginS = b.endStopMarginS;
        guardLeadS = b.guardLeadS;
        parkSettleS = b.parkSettleS;
        leaveClearM = b.leaveClearM;
        planTimeoutMs = b.planTimeoutMs;
        replanMinIntervalS = b.replanMinIntervalS;
        stalePoseM = b.stalePoseM;
        poseJumpM = b.poseJumpM;
        arriveHoldS = b.arriveHoldS;
        noReplanM = b.noReplanM;
        shotRefuseS = b.shotRefuseS;
        partnerClaimAvail = b.partnerClaimAvail;
        autoSpillXMaxM = b.autoSpillXMaxM;
        flowerUnlockMarginS = b.flowerUnlockMarginS;
        p6RowXM = b.p6RowXM;
        p6RowYM = b.p6RowYM;
        p6RowHeadingRad = b.p6RowHeadingRad;
        p6HoldUntilS = b.p6HoldUntilS;
        p6ParkSpot = clampInt(b.p6ParkSpot, 0, 2);
        pollenHit = clamp01(b.pollenHit);
        nectarHit = clamp01(b.nectarHit);
        onMoveHitFactor = clamp01(b.onMoveHitFactor);
        gardenPick = clamp01(b.gardenPick);
        gardenCornerPick = clamp01(b.gardenCornerPick);
        flowerDrainAll = clamp01(b.flowerDrainAll);
        lanePick = clamp01(b.lanePick);
        spillPick = clamp01(b.spillPick);
        seenPick = clamp01(b.seenPick);
        flowerPullS = b.flowerPullS;
        pullsMaxAuto = clampInt(b.pullsMaxAuto, 0, 2);
        flowerPullAllowed = b.flowerPullAllowed;
        flowerLobAllowed = b.flowerLobAllowed;
        gardenSweepS = b.gardenSweepS;
        gardenCornerS = b.gardenCornerS;
        laneSweepMps = Math.max(0.05, b.laneSweepMps);
        cadencePollenS = b.cadencePollenS;
        cadenceNectarS = b.cadenceNectarS;
        spinupS = b.spinupS;
        settleS = b.settleS;
        flightS = b.flightS;
        teleopHorizonS = b.teleopHorizonS;
        endgameS = b.endgameS;
        yieldS = b.yieldS;
        scanS = b.scanS;
    }

    /**
     * From the tipping ball's landing to the first tag frame that opens the robot's mid-tip window (s) [est]: the tags
     * see the CELL move within a frame or two of the swing's start.
     */
    public static final double TIP_SEEN_LATENCY_S = 0.1;

    /** The post-TIP dead time from the tipping ball's landing to the fire gate opening again (s). */
    public double tipDeadS() {
        return TIP_SEEN_LATENCY_S + hiveTipWindowS;
    }

    /** From the tipping ball's release to the new up CELL being ready to shoot at (s): flight plus dead time. */
    public double cellReadyAfterReleaseS() {
        return flightS + tipDeadS();
    }

    /** The tip ramp's low end and threshold in thirds of a POLLEN (the fill table's bins). */
    public double rampLowThirds() {
        return tipRampLowEq * 3.0;
    }

    public double thresholdThirds() {
        return tipThresholdEq * 3.0;
    }

    /** A NECTAR's weight in thirds, rounded to the nearest bin (5 at the default 5/3 eq). */
    public int nectarThirds() {
        return (int) StrictMath.round(nectarEq * 3.0);
    }

    /** The AUTO-PLANNER.md 19 start values with FLOWER pulls allowed (tests and the desktop sim). Allocates. */
    public static PlannerConfig defaults() {
        return new Builder().build();
    }

    /** The config from the step-3 tuning view. Allocates: call only when a planner tunable changed. */
    public static PlannerConfig from(TuningView v) {
        return builderFrom(v).build();
    }

    /** A builder holding the step-3 tuning view's values (the defaults for anything the view lacks). Allocates. */
    public static Builder builderFrom(TuningView v) {
        Builder b = new Builder();
        if (v == null) {
            return b;
        }
        b.maxDepth = i(v, "MAX_DEPTH", b.maxDepth);
        b.maxCandidates = i(v, "MAX_CANDIDATES", b.maxCandidates);
        b.maxChanceSplits = i(v, "MAX_CHANCE_SPLITS", b.maxChanceSplits);
        b.rho = d(v, "RHO_PTS_PER_S", b.rho);
        b.commitBonus = d(v, "COMMIT_BONUS_PTS", b.commitBonus);
        b.planTimeoutMs = d(v, "PLAN_TIMEOUT_MS", b.planTimeoutMs);
        b.replanMinIntervalS = d(v, "REPLAN_MIN_INTERVAL_S", b.replanMinIntervalS);
        b.lateTipReleaseS = d(v, "LATE_TIP_RELEASE_S", b.lateTipReleaseS);
        b.teleopHorizonS = d(v, "TELEOP_HORIZON_S", b.teleopHorizonS);
        b.kappaBank = d(v, "KAPPA_BANK", b.kappaBank);
        b.kappaHold = d(v, "KAPPA_HOLD", b.kappaHold);
        b.swarmInsurance = d(v, "SWARM_INSURANCE_PTS", b.swarmInsurance);
        b.tipThresholdEq = d(v, "TIP_THRESHOLD_EQ", b.tipThresholdEq);
        b.tipRampLowEq = d(v, "TIP_RAMP_LOW_EQ", b.tipRampLowEq);
        b.nectarEq = d(v, "NECTAR_EQ", b.nectarEq);
        b.tipConfirmS = d(v, "TIP_CONFIRM_S", b.tipConfirmS);
        int tw = v.slotOf("Loc.HIVE_TIP_WINDOW_S", 0);
        if (tw >= 0 && !Double.isNaN(v.getDouble(tw))) {
            b.hiveTipWindowS = v.getDouble(tw);
        }
        b.tipPauseP = d(v, "TIP_PAUSE_P", b.tipPauseP);
        b.timeP90Factor = d(v, "TIME_P90_FACTOR", b.timeP90Factor);
        b.parkMarginS = d(v, "PARK_MARGIN_S", b.parkMarginS);
        b.endStopMarginS = d(v, "END_STOP_MARGIN_S", b.endStopMarginS);
        b.guardLeadS = d(v, "GUARD_LEAD_S", b.guardLeadS);
        b.parkSettleS = d(v, "PARK_SETTLE_S", b.parkSettleS);
        b.leaveClearM = d(v, "LEAVE_CLEAR_M", b.leaveClearM);
        b.stalePoseM = d(v, "STALE_POSE_M", b.stalePoseM);
        b.poseJumpM = d(v, "POSE_JUMP_M", b.poseJumpM);
        b.arriveHoldS = d(v, "ARRIVE_HOLD_S", b.arriveHoldS);
        b.noReplanM = d(v, "NO_REPLAN_M", b.noReplanM);
        b.shotRefuseS = d(v, "SHOT_REFUSE_S", b.shotRefuseS);
        b.partnerClaimAvail = d(v, "PARTNER_CLAIM_AVAIL", b.partnerClaimAvail);
        b.autoSpillXMaxM = d(v, "AUTO_SPILL_X_MAX_M", b.autoSpillXMaxM);
        b.flowerUnlockMarginS = d(v, "FLOWER_UNLOCK_MARGIN_S", b.flowerUnlockMarginS);
        b.pollenHit = d(v, "POLLEN_HIT", b.pollenHit);
        b.nectarHit = d(v, "NECTAR_HIT", b.nectarHit);
        b.onMoveHitFactor = d(v, "ON_MOVE_HIT_FACTOR", b.onMoveHitFactor);
        b.flowerPullS = d(v, "FLOWER_PULL_S", b.flowerPullS);
        b.pullsMaxAuto = i(v, "PULLS_MAX_AUTO", b.pullsMaxAuto);
        b.gardenSweepS = d(v, "GARDEN_SWEEP_S", b.gardenSweepS);
        b.gardenCornerS = d(v, "GARDEN_CORNER_S", b.gardenCornerS);
        b.laneSweepMps = d(v, "LANE_SWEEP_MPS", b.laneSweepMps);
        b.cadencePollenS = d(v, "CADENCE_POLLEN_S", b.cadencePollenS);
        b.cadenceNectarS = d(v, "CADENCE_NECTAR_S", b.cadenceNectarS);
        b.spinupS = d(v, "SPINUP_S", b.spinupS);
        b.settleS = d(v, "SETTLE_S", b.settleS);
        b.flightS = d(v, "FLIGHT_S", b.flightS);
        b.p6RowXM = d(v, "P6_ROW_X_M", b.p6RowXM);
        b.p6RowYM = d(v, "P6_ROW_Y_M", b.p6RowYM);
        b.p6RowHeadingRad = d(v, "P6_ROW_HEADING_RAD", b.p6RowHeadingRad);
        b.p6HoldUntilS = d(v, "P6_HOLD_UNTIL_S", b.p6HoldUntilS);
        b.p6ParkSpot = i(v, "P6_PARK_SPOT", b.p6ParkSpot);
        b.endgameS = d(v, "ENDGAME_S", b.endgameS);
        b.yieldS = d(v, "YIELD_S", b.yieldS);
        b.scanS = d(v, "SCAN_S", b.scanS);
        int lob = v.slotOf("Planner.FLOWER_LOB_ENABLED", 0);
        b.flowerLobAllowed = lob >= 0 && v.getBoolean(lob);
        // the FLOWER pull gates (AUTO-PLANNER.md 8.1): the rule flag, and the bench gate under match lock
        int en = v.slotOf("Shovel.FLOWER_PULL_ENABLED", 0);
        int bench = v.slotOf("Shovel.PULL_BENCH_PASSED", 0);
        boolean enabled = en < 0 || v.getBoolean(en);
        boolean benchOk = bench >= 0 && v.getBoolean(bench);
        b.flowerPullAllowed = enabled && (benchOk || !MatchLock.MATCH_LOCK);
        return b;
    }

    private static double d(TuningView v, String name, double fallback) {
        int s = v.slotOf("Planner." + name, 0);
        if (s < 0) {
            return fallback;
        }
        double x = v.getDouble(s);
        return Double.isNaN(x) ? fallback : x;
    }

    private static int i(TuningView v, String name, int fallback) {
        int s = v.slotOf("Planner." + name, 0);
        return s < 0 ? fallback : v.getInt(s);
    }

    private static int clampInt(int x, int lo, int hi) {
        return x < lo ? lo : x > hi ? hi : x;
    }

    private static double clamp01(double x) {
        return x < 0.0 ? 0.0 : x > 1.0 ? 1.0 : x;
    }

    /**
     * A mutable set of planner values. Its start values are the {@code QbTuning.Planner} start values of AUTO-PLANNER.md
     * 19 (written here, never read live: {@code TunableReadsTest}) and the rates of 7.3 [est].
     */
    public static final class Builder {
        int maxDepth = 3;
        int maxCandidates = 6;
        int maxChanceSplits = 1;
        double rho = 1.0;
        double commitBonus = 0.5;
        double kappaBank = 0.85;
        double kappaHold = 0.70;
        double swarmInsurance = 3.0;
        double tipThresholdEq = 8.0;
        double tipRampLowEq = 7.0;
        double nectarEq = 1.6667;
        double tipConfirmS = 1.6;
        /** {@code QbTuning.Loc.HIVE_TIP_WINDOW_S}'s start value. */
        double hiveTipWindowS = 2.1;
        double tipPauseP = 0.8;
        double lateTipReleaseS = 29.4;
        double timeP90Factor = 1.15;
        double parkMarginS = 1.0;
        double endStopMarginS = 0.3;
        double guardLeadS = 0.1;
        double parkSettleS = 0.3;
        double leaveClearM = 0.0508;
        double planTimeoutMs = 150.0;
        double replanMinIntervalS = 0.25;
        double stalePoseM = 0.1016;
        double poseJumpM = 0.0762;
        double arriveHoldS = 0.10;
        double noReplanM = 0.508;
        double shotRefuseS = 1.0;
        double partnerClaimAvail = 0.1;
        double autoSpillXMaxM = 1.5494;
        double flowerUnlockMarginS = 1.0;
        double p6RowXM = 0.0356;
        double p6RowYM = 1.93;
        double p6RowHeadingRad = 0.0;
        double p6HoldUntilS = 26.0;
        int p6ParkSpot = 2;
        double pollenHit = 0.85;
        double nectarHit = 0.80;
        double onMoveHitFactor = 0.90;
        double gardenPick = 0.95;
        double gardenCornerPick = 0.85;
        double flowerDrainAll = 0.90;
        double lanePick = 0.95;
        double spillPick = 0.75;
        double seenPick = 0.80;
        double flowerPullS = 3.1;
        int pullsMaxAuto = 2;
        boolean flowerPullAllowed = true;
        boolean flowerLobAllowed = false;
        double gardenSweepS = 2.0;
        double gardenCornerS = 2.9;
        double laneSweepMps = 0.6;
        double cadencePollenS = 0.35;
        double cadenceNectarS = 0.50;
        double spinupS = 0.5;
        double settleS = 0.15;
        double flightS = 0.45;
        double teleopHorizonS = 12.0;
        double endgameS = 30.0;
        double yieldS = 1.0;
        double scanS = 0.8;

        public Builder maxDepth(int v) {
            maxDepth = v;
            return this;
        }

        public Builder maxCandidates(int v) {
            maxCandidates = v;
            return this;
        }

        public Builder maxChanceSplits(int v) {
            maxChanceSplits = v;
            return this;
        }

        public Builder rho(double v) {
            rho = v;
            return this;
        }

        public Builder commitBonus(double v) {
            commitBonus = v;
            return this;
        }

        public Builder planTimeoutMs(double v) {
            planTimeoutMs = v;
            return this;
        }

        public Builder replanMinInterval(double v) {
            replanMinIntervalS = v;
            return this;
        }

        public Builder lateTipRelease(double v) {
            lateTipReleaseS = v;
            return this;
        }

        public Builder teleopHorizon(double v) {
            teleopHorizonS = v;
            return this;
        }

        /** Both standing hit chances (the benchmark's hit rate; NECTAR 0.05 below POLLEN, as in 7.3). */
        public Builder hitRate(double pollen) {
            pollenHit = pollen;
            nectarHit = Math.max(0.0, pollen - 0.05);
            return this;
        }

        /** The robot's HIVE mid-tip window (s; the benchmark's model-mismatch rows). */
        public Builder hiveTipWindowS(double v) {
            hiveTipWindowS = v;
            return this;
        }

        public Builder flowerPullS(double v) {
            flowerPullS = v;
            return this;
        }

        public Builder flowerPullAllowed(boolean v) {
            flowerPullAllowed = v;
            return this;
        }

        public Builder pullsMaxAuto(int v) {
            pullsMaxAuto = v;
            return this;
        }

        public Builder gardenSweepS(double v) {
            gardenSweepS = v;
            return this;
        }

        public Builder p6HoldUntilS(double v) {
            p6HoldUntilS = v;
            return this;
        }

        public Builder timeP90Factor(double v) {
            timeP90Factor = v;
            return this;
        }

        public PlannerConfig build() {
            return new PlannerConfig(this);
        }
    }
}
