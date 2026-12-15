package org.firstinspires.ftc.teamcode.sim;

import java.util.function.Function;

/**
 * SHADOW against APPLY, side by side, loop by loop (LOCALIZATION.md 12.2 and 12.3 item 1; M3-PLAN.md 6, G19): two
 * runs built from the same scenario and seed, one with {@code QbTuning.Loc.EST_MODE} = SHADOW and one with APPLY
 * ({@link SimWorld.Options#estMode}; {@link MatchRunner} sets the tunable before each runner's loop, so they
 * interleave). The best pose is the same in both modes by design, so after every loop the two fused poses must agree
 * within {@link #POS_TOL_M} and {@link #HEAD_TOL_RAD}, and no loop of the APPLY run may land a range update and a folded
 * estimator correction together. The sims share nothing (each has its own world and seed streams), so any difference
 * is the robot's. Replay of the golden logs in both modes is CORE's (handoffs).
 */
public final class ModeCompare {
    /** 1 mm. */
    public static final double POS_TOL_M = 0.001;
    /** 0.05 deg. */
    public static final double HEAD_TOL_RAD = StrictMath.toRadians(0.05);

    public final Scenarios.LocRun shadow;
    public final Scenarios.LocRun apply;
    /** Loops compared. */
    public long loops;
    /** The worst differences seen. */
    public double maxPosDiffM;
    public double maxHeadDiffRad;
    /** The first loop over a tolerance (-1 if none). */
    public long firstOverLoop = -1;
    /** APPLY loops with both a range update and a fold. */
    public long rangeAndFoldLoops;
    /** Loops on which APPLY folded a correction (a sanity count: the comparison means something only if it folds). */
    public long foldLoops;
    /** True when the localizer publishes the range-update and fold flags ({@link LocTruth.Probe#hasModeSignals}). */
    public boolean modeSignals;

    /** Builds both runs from {@code build} (called with the options' EST_MODE already set). */
    public ModeCompare(Function<Integer, Scenarios.LocRun> build) {
        shadow = build.apply(MatchRunner.EST_SHADOW);
        apply = build.apply(MatchRunner.EST_APPLY);
        if (shadow.world().options.estMode != MatchRunner.EST_SHADOW
                || apply.world().options.estMode != MatchRunner.EST_APPLY) {
            throw new IllegalArgumentException("build must pass the mode to SimWorld.Options.estMode");
        }
    }

    /** One loop of each run, then the comparison. */
    public void loop() {
        shadow.loop();
        apply.loop();
        loops++;
        LocTruth.Probe a = shadow.probe;
        LocTruth.Probe b = apply.probe;
        double dp = StrictMath.hypot(a.xM - b.xM, a.yM - b.yM);
        double dh = Math.abs(PinpointPlant.wrap(a.headingRad - b.headingRad));
        maxPosDiffM = Math.max(maxPosDiffM, dp);
        maxHeadDiffRad = Math.max(maxHeadDiffRad, dh);
        if ((dp > POS_TOL_M || dh > HEAD_TOL_RAD) && firstOverLoop < 0) {
            firstOverLoop = loops;
        }
        modeSignals = b.hasModeSignals;
        if (b.fold) {
            foldLoops++;
        }
        if (b.rangeUpdate && b.fold) {
            rangeAndFoldLoops++;
        }
    }

    /** {@code n} loops. */
    public void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    /** Both runs: INIT, START together, then AUTO until sim time {@code untilS}. */
    public void runAuto(double seconds) {
        loops(Scenarios.INIT_LOOPS);
        shadow.start();
        apply.start();
        double end = Scenarios.LocRun.startS(Scenarios.INIT_LOOPS) + seconds;
        while (shadow.world().nowS() < end) {
            loop();
        }
    }

    /** One line for a failure message. */
    public String summary() {
        return "loops=" + loops + " maxPos=" + Math.round(maxPosDiffM * 1e6) / 1000.0 + " mm maxHead="
                + Math.round(StrictMath.toDegrees(maxHeadDiffRad) * 1e4) / 1e4 + " deg firstOver=" + firstOverLoop
                + " folds=" + foldLoops + " rangeAndFold=" + rangeAndFoldLoops;
    }
}
