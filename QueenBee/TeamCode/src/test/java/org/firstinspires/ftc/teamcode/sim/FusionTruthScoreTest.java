package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.util.Map;

/**
 * Truth scoring (LOCALIZATION.md 18.2 item 5; TEST-PLAN.md 4.7 and 6.13): ATE, NEES, and the per-reason confusion
 * matrix over three 60 s stretches of the match, written to {@code build/reports/loc-truth.md}. The matrix is what
 * decides {@code TAG_D2_GATE_ENABLED} (8.6 [C]). The scorer's own arithmetic is checked first on known answers (always
 * runs); the robot part is gated until CORE phase B ({@code LocSimGate.WIRED}, G15).
 */
public class FusionTruthScoreTest {
    @Test
    public void scorerKnownAnswers() {
        LocTruth t = new LocTruth();
        LocTruth.Probe p = new LocTruth.Probe();
        p.xM = 1.03;
        p.yM = 2.0;
        p.headingRad = 0.0;
        p.hasCovariance = true;
        p.p[0] = 0.01 * 0.01;
        p.p[4] = 0.01 * 0.01;
        p.p[8] = 0.01 * 0.01;
        p.fixAgeS = 0.1;
        t.sample(1.0, 2.0, 0.0, p);
        assertEquals("3 cm error over a 1 cm sigma: NEES 9", 9.0, t.nees.mean(), 1e-9);
        assertEquals(0.03, t.posErr.rms(), 1e-12);
        assertEquals(0.03, t.posErrFresh.quantile(0.95), 1e-12);
        t.decision("tag", "ACCEPTED", true);
        t.decision("tag", "ACCEPTED", false);
        t.decision("tag", "JUMP", true);
        assertEquals(0.5, t.acceptedBadFraction("tag"), 1e-12);
        t.nis("wall", 2.0, 1);
        assertEquals(2.0, t.nis.get("wall").mean(), 1e-12);
        // The turned-in-place detector: 1.2 s at 120 deg/s, still, plan 0: trips; a planned turn does not.
        for (int i = 0; i < 60; i++) {
            t.spin(i * 0.02, 0.02, StrictMath.toRadians(120.0), 0.0, 0.0);
        }
        assertTrue(t.turnedInPlace);
        LocTruth u = new LocTruth();
        for (int i = 0; i < 100; i++) {
            u.spin(i * 0.02, 0.02, StrictMath.toRadians(120.0), 0.0, StrictMath.toRadians(120.0));
        }
        assertFalse(u.turnedInPlace);
        assertTrue(t.report("known").contains("| tag | ACCEPTED | 1 | 1 | 0 | 0 |"));
    }

    @Test
    public void matchStretchesAreScoredAndReported() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
        LocTruth all = new LocTruth();
        for (long seed = 1; seed <= 3; seed++) {
            Scenarios.LocRun run = Scenarios.locMatch(seed, new SimKineticPort());
            Scenarios.runAuto(run, 60.0);
            all.merge(run.truth);
        }
        File f = all.writeReport("FusionTruthScoreTest: 3 seeds, 60 s");
        assertTrue(f.isFile());
        Map<String, LocTruth.Cell> tags = all.confusion.get("tag");
        assertTrue("tag decisions scored", tags != null && tags.containsKey("ACCEPTED"));
        assertTrue("ATE p95 " + all.posErr.quantile(0.95), all.posErr.quantile(0.95) <= 0.080);
        double nees = all.nees.mean();
        LocSimGate.band("NEES mean " + nees, nees >= 2.0 && nees <= 4.0);
        LocSimGate.ratchet("NEES mean", "truthScoreNeesMean", nees);
    }
}
