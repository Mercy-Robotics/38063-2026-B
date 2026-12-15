package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

import java.util.Map;

/**
 * LOCALIZATION.md 18.2: 20 fixed seeds of the 160 s match ({@link Scenarios#locMatch}: Pinpoint scale error 1% and
 * slips, the camera noise and latency model, a HIVE TIP at 40 s, Limelight dropouts, a partner robot by a wall sensor,
 * a clear-panel read-through, a bump that lifts the pods, and a pod-heading fault in seed 7), scored against the
 * truth with the 18.2 pass bands [est]. Gated until CORE phase B wires the localizer ({@code LocSimGate.WIRED}, G15).
 */
public class LocSimTest {
    /** LocSimGate.LOC_SIM_SEEDS (both seed sets). */
    static final int SEEDS = 20;

    @Before
    public void gate() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
    }

    @Test
    public void twentySeedsOfThe160sMatchStayInsideThe18_2Bands() {
        LocTruth all = new LocTruth();
        long wrongState = 0;
        long badWalls = 0;
        for (long seed = 1; seed <= SEEDS; seed++) {
            Scenarios.LocRun run = Scenarios.locMatch(seed, new SimKineticPort());
            Scenarios.runAuto(run, Scenarios.LOC_MATCH_S);
            assertTrue("seed " + seed + ": the localizer is wired", run.probe.wired);
            assertFalse("seed " + seed + ": no turn in place", run.truth.turnedInPlace);
            wrongState += run.wrongStateTagUpdates;
            badWalls += run.badWallAccepts;
            all.merge(run.truth);
        }
        all.writeReport("LocSimTest: " + SEEDS + " seeds of the 160 s match");
        LocSimGate.band("p95 with a fresh fix: " + all.posErrFresh.quantile(0.95),
                all.posErrFresh.quantile(0.95) <= 0.030);
        LocSimGate.band("p95 over the match: " + all.posErr.quantile(0.95), all.posErr.quantile(0.95) <= 0.080);
        LocSimGate.band("heading p95: " + StrictMath.toDegrees(all.headErr.quantile(0.95)),
                all.headErr.quantile(0.95) <= StrictMath.toRadians(1.0));
        assertEquals("wrong-state tag updates after the TIP", 0L, wrongState);
        assertEquals("updates from a blocked or read-through wall reading", 0L, badWalls);
        double nees = all.nees.mean();
        LocSimGate.band("NEES mean " + nees, nees >= 2.0 && nees <= 4.0);
        assertFalse("NIS per source is published (handoffs: PoseState lastUpdateD2)", all.nis.isEmpty());
        for (Map.Entry<String, LocTruth.Samples> e : all.nis.entrySet()) {
            double m = e.getValue().mean();
            LocSimGate.band("NIS mean " + e.getKey() + " " + m, m >= 0.5 && m <= 2.0);
        }
        LocSimGate.band("accepted-but-bad tag frames " + all.acceptedBadFraction("tag"),
                all.acceptedBadFraction("tag") < 0.01);
        // the bands above print until the sim is calibrated; the ratchet keeps them from getting worse (M3 review)
        LocSimGate.ratchet("fresh-fix p95", "freshP95M", all.posErrFresh.quantile(0.95));
        LocSimGate.ratchet("match p95", "matchP95M", all.posErr.quantile(0.95));
        LocSimGate.ratchet("heading p95 (deg)", "headingP95Deg", StrictMath.toDegrees(all.headErr.quantile(0.95)));
        LocSimGate.ratchet("NEES mean", "neesMean", nees);
        LocSimGate.ratchet("accepted-but-bad tag frames", "acceptedBadTag", all.acceptedBadFraction("tag"));
    }
}
