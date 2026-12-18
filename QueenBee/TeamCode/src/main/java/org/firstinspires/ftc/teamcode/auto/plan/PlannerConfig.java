package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The immutable planner settings a job carries (AUTO-PLANNER.md 4.1: the worker never reads tunables). Rebuilt on the
 * main thread only when a {@code QbTuning.Planner} value changes, handed over by reference with the job. Lane A owns
 * this file and adds the remaining AUTO-PLANNER.md 19 values and the rates table.
 */
public final class PlannerConfig {
    public final int maxDepth;
    public final int maxCandidates;
    public final int maxChanceSplits;
    public final int maxNodes;
    public final double rhoPtsPerS;
    public final double commitBonusPts;
    public final double planTimeoutMs;
    public final double replanMinIntervalS;
    public final double lateTipReleaseS;
    public final double teleopHorizonS;

    public PlannerConfig(int maxDepth, int maxCandidates, int maxChanceSplits, double rhoPtsPerS, double commitBonusPts,
                         double planTimeoutMs, double replanMinIntervalS, double lateTipReleaseS,
                         double teleopHorizonS) {
        this.maxDepth = maxDepth;
        this.maxCandidates = maxCandidates;
        this.maxChanceSplits = maxChanceSplits;
        this.maxNodes = QbTuning.Planner.MAX_NODES;
        this.rhoPtsPerS = rhoPtsPerS;
        this.commitBonusPts = commitBonusPts;
        this.planTimeoutMs = planTimeoutMs;
        this.replanMinIntervalS = replanMinIntervalS;
        this.lateTipReleaseS = lateTipReleaseS;
        this.teleopHorizonS = teleopHorizonS;
    }

    /** The config from the step-3 tuning view. Allocates: call only when a planner tunable changed. */
    public static PlannerConfig from(TuningView v) {
        return new PlannerConfig(
                v.getInt(v.slotOf("Planner.MAX_DEPTH", 0)),
                v.getInt(v.slotOf("Planner.MAX_CANDIDATES", 0)),
                v.getInt(v.slotOf("Planner.MAX_CHANCE_SPLITS", 0)),
                v.getDouble(v.slotOf("Planner.RHO_PTS_PER_S", 0)),
                v.getDouble(v.slotOf("Planner.COMMIT_BONUS_PTS", 0)),
                v.getDouble(v.slotOf("Planner.PLAN_TIMEOUT_MS", 0)),
                v.getDouble(v.slotOf("Planner.REPLAN_MIN_INTERVAL_S", 0)),
                v.getDouble(v.slotOf("Planner.LATE_TIP_RELEASE_S", 0)),
                v.getDouble(v.slotOf("Planner.TELEOP_HORIZON_S", 0)));
    }
}
