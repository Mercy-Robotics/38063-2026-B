package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

import java.util.Map;

/**
 * TEST-PLAN.md 6.13 "Fusion" (LOCALIZATION.md 18.2 item 6): each scenario at 5 seeds on the L route, the disturbance
 * {@link Scenarios#FUSION_AT_AFTER_START_S} after START, its expected reject reasons seen, and its error bound [est];
 * over every scenario together the 18.2 NEES, NIS, and accepted-but-bad bands. Gated until CORE phase B
 * ({@code LocSimGate.WIRED}, G15).
 */
public class FusionScenarioTest {
    static final int SEEDS = 5;
    static final double RUN_S = 9.0;

    @Before
    public void gate() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
    }

    private static double at() {
        return Scenarios.LocRun.startS(Scenarios.INIT_LOOPS) + Scenarios.FUSION_AT_AFTER_START_S;
    }

    private static Scenarios.LocRun run(Scenarios.Fusion f, long seed) {
        Scenarios.LocRun r = Scenarios.fusion(f, seed, new SimKineticPort());
        Scenarios.runAuto(r, RUN_S);
        String what = f + " seed " + seed;
        for (String reason : f.expected) {
            if (f == Scenarios.Fusion.BUMP && !"ROBOT_TILTED".equals(reason)) {
                continue;                                  // the wall reasons appear only near a wall
            }
            if (f == Scenarios.Fusion.WALL_BALL && "BLOCKED".equals(reason)) {
                // A floor ball never reaches a near-wall cone: the sensors sit 0.15 to 0.26 m up (QbConfig.WallSensors)
                // and a 12.5 deg half-cone dips to a ball's top only 0.28 to 0.75 m out, past R_CLEAN, so the face is
                // NOT_NEAR_WALL first (9.3 order). BLOCKED itself is WallUpdateTest's; here zero bad accepts is checked
                // (docs/m3/M3-REPORT.md, gaps).
                continue;
            }
            assertTrue(what + ": expected " + reason + " in " + r.reasonsSeen, r.reasonsSeen.contains(reason));
        }
        assertTrue(what + ": no turn in place", !r.truth.turnedInPlace);
        return r;
    }

    @Test
    public void sideShoveIsMeasuredByThePods() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.SHOVE, s);
            double p95 = r.errP95(at() + 1.3, at() + 3.0);
            assertTrue("shove seed " + s + ": p95 " + p95, p95 <= 0.030);
        }
    }

    @Test
    public void bumpRefusesTiltedFramesAndRecoversWithin3s() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.BUMP, s);
            double p95 = r.errP95(at() + 3.2, at() + 5.0);
            assertTrue("bump seed " + s + ": p95 after 3 s " + p95, p95 <= 0.030);
        }
    }

    @Test
    public void turretSlewAcceptsNoFixOver30mm() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.TURRET_SLEW, s);
            assertEquals("turret seed " + s, 0L, r.badTagFixes30mm);
        }
    }

    @Test
    public void tagsBlockedCoastAt2mmPerMeter() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.TAGS_BLOCKED, s);
            double grow = r.errAt(at() + 3.0) - r.errAt(at());
            double driven = r.distAt(at() + 3.0) - r.distAt(at());
            assertTrue("blocked seed " + s + ": grew " + grow + " m over " + driven + " m",
                    grow <= 0.002 * driven + 0.002);
        }
    }

    @Test
    public void hiveTipMakesNoWrongStateUpdate() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.HIVE_TIP, s);
            assertEquals("tip seed " + s, 0L, r.wrongStateTagUpdates);
            // Early-swing frames the fit cannot yet tell from noise may feed a fix (the single-CELL creep guard,
            // Loc.TAG_CREEP_MM, stops the drag); the 18.2 band bounds the damage (docs/m3/M3-REPORT.md, gaps).
            LocSimGate.band("tip seed " + s + ": p95 " + r.truth.posErr.quantile(0.95) + " (moving-CELL accepts "
                    + r.movingCellTagUpdates + ", up to " + r.maxAcceptedOffStateM + " m off the row)",
                    r.truth.posErr.quantile(0.95) <= 0.080);
        }
    }

    @Test
    public void limelightRebootLocksWithin2GoodFrames() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.LL_REBOOT, s);
            int n = r.framesToFirstAccept(at() + 2.0);
            assertTrue("reboot seed " + s + ": frames to the first lock " + n, n >= 1 && n <= 2);
        }
    }

    @Test
    public void latencySpikeMakesNoJumpOverHalfAnInch() {
        for (long s = 1; s <= SEEDS; s++) {
            Scenarios.LocRun r = run(Scenarios.Fusion.LATENCY_SPIKE, s);
            assertTrue("spike seed " + s + ": " + r.maxJumpM, r.maxJumpM <= 0.5 * 0.0254);
        }
    }

    @Test
    public void pinpointNotReadyAtStartFoldsNoTagBeforeReady() {
        for (long s = 1; s <= SEEDS; s++) {
            assertEquals("not-ready seed " + s, 0L, run(Scenarios.Fusion.PINPOINT_NOT_READY, s).tagFixesBeforeReady);
        }
    }

    @Test
    public void wallSensorBlockedByABallIsNeverUsed() {
        for (long s = 1; s <= SEEDS; s++) {
            assertEquals("ball seed " + s, 0L, run(Scenarios.Fusion.WALL_BALL, s).badWallAccepts);
        }
    }

    @Test
    public void everyScenarioTogetherStaysInTheConsistencyBands() {
        LocTruth all = new LocTruth();
        for (Scenarios.Fusion f : Scenarios.Fusion.values()) {
            for (long s = 1; s <= SEEDS; s++) {
                all.merge(run(f, s).truth);
            }
        }
        double nees = all.nees.mean();
        LocSimGate.band("NEES mean " + nees, nees >= 2.0 && nees <= 4.0);
        for (Map.Entry<String, LocTruth.Samples> e : all.nis.entrySet()) {
            double m = e.getValue().mean();
            LocSimGate.band("NIS mean " + e.getKey() + " " + m, m >= 0.5 && m <= 2.0);
        }
        LocSimGate.band("accepted-but-bad tags " + all.acceptedBadFraction("tag"), all.acceptedBadFraction("tag") < 0.01);
    }
}
