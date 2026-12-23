package org.firstinspires.ftc.teamcode.sim;

import java.util.function.Function;

/**
 * SHADOW and APPLY runs of one scenario and seed, interleaved loop by loop: poses must agree within the tolerances,
 * and APPLY never lands a range update and a folded correction in one loop.
 */
public final class ModeCompare {
    /** 1 mm. */
    public static final double POS_TOL_M = 0.001;
    /** 0.05 deg. */
    public static final double HEAD_TOL_RAD = StrictMath.toRadians(0.05);

    public final LocScenarios.LocRun shadow;
    public final LocScenarios.LocRun apply;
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

    /** Builds both runs from {@code build} (called with the options' EST_MODE already set). */
    public ModeCompare(Function<Integer, LocScenarios.LocRun> build) {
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
        loops(LocScenarios.INIT_LOOPS);
        shadow.start();
        apply.start();
        double end = LocScenarios.LocRun.startS(LocScenarios.INIT_LOOPS) + seconds;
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
