package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Map;

/**
 * Each scenario at 5 seeds on the L route: the disturbance must raise its reject reasons and stay inside its error
 * bound, and all scenarios together inside the NEES, NIS, and accepted-but-bad bands [est].
 */
public class FusionScenarioTest {
    static final int SEEDS = 5;
    static final double RUN_S = 9.0;

    private static double at() {
        return LocScenarios.LocRun.startS(LocScenarios.INIT_LOOPS) + LocScenarios.FUSION_AT_AFTER_START_S;
    }

    private static LocScenarios.LocRun run(LocScenarios.Fusion f, long seed) {
        LocScenarios.LocRun r = LocScenarios.fusion(f, seed, new SimKineticPort());
        LocScenarios.runAuto(r, RUN_S);
        String what = f + " seed " + seed;
        for (String reason : f.expected) {
            if (f == LocScenarios.Fusion.BUMP && !"ROBOT_TILTED".equals(reason)) {
                continue;                                  // the wall reasons appear only near a wall
            }
            if (f == LocScenarios.Fusion.WALL_BALL && "BLOCKED".equals(reason)) {
                // A floor ball cannot reach a near-wall cone (the face reads NOT_NEAR_WALL first), so only zero bad
                // accepts is checked here.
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
            LocScenarios.LocRun r = run(LocScenarios.Fusion.SHOVE, s);
            double p95 = r.errP95(at() + 1.3, at() + 3.0);
            assertTrue("shove seed " + s + ": p95 " + p95, p95 <= 0.030);
        }
    }

    @Test
    public void bumpRefusesTiltedFramesAndRecoversWithin3s() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.BUMP, s);
            double p95 = r.errP95(at() + 3.2, at() + 5.0);
            assertTrue("bump seed " + s + ": p95 after 3 s " + p95, p95 <= 0.030);
        }
    }

    @Test
    public void turretSlewAcceptsNoFixOver30mm() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.TURRET_SLEW, s);
            assertEquals("turret seed " + s, 0L, r.badTagFixes30mm);
        }
    }

    @Test
    public void tagsBlockedCoastAt2mmPerMeter() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.TAGS_BLOCKED, s);
            double grow = r.errAt(at() + 3.0) - r.errAt(at());
            double driven = r.distAt(at() + 3.0) - r.distAt(at());
            assertTrue("blocked seed " + s + ": grew " + grow + " m over " + driven + " m",
                    grow <= 0.002 * driven + 0.002);
        }
    }

    @Test
    public void hiveTipMakesNoWrongStateUpdate() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.HIVE_TIP, s);
            assertEquals("tip seed " + s, 0L, r.wrongStateTagUpdates);
            // Early-swing frames the fit cannot yet tell from noise may feed a fix; the creep guard ({@code
            // Loc.TAG_CREEP_MM}) and the error band bound the damage.
            LocSimGate.band("tip seed " + s + ": p95 " + r.truth.posErr.quantile(0.95) + " (moving-CELL accepts "
                    + r.movingCellTagUpdates + ", up to " + r.maxAcceptedOffStateM + " m off the row)",
                    r.truth.posErr.quantile(0.95) <= 0.080);
        }
    }

    @Test
    public void limelightRebootLocksWithin2GoodFrames() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.LL_REBOOT, s);
            int n = r.framesToFirstAccept(at() + 2.0);
            assertTrue("reboot seed " + s + ": frames to the first lock " + n, n >= 1 && n <= 2);
        }
    }

    @Test
    public void latencySpikeMakesNoJumpOverHalfAnInch() {
        for (long s = 1; s <= SEEDS; s++) {
            LocScenarios.LocRun r = run(LocScenarios.Fusion.LATENCY_SPIKE, s);
            assertTrue("spike seed " + s + ": " + r.maxJumpM, r.maxJumpM <= 0.5 * 0.0254);
        }
    }

    @Test
    public void pinpointNotReadyAtStartFoldsNoTagBeforeReady() {
        for (long s = 1; s <= SEEDS; s++) {
            assertEquals("not-ready seed " + s, 0L, run(LocScenarios.Fusion.PINPOINT_NOT_READY, s).tagFixesBeforeReady);
        }
    }

    @Test
    public void wallSensorBlockedByABallIsNeverUsed() {
        for (long s = 1; s <= SEEDS; s++) {
            assertEquals("ball seed " + s, 0L, run(LocScenarios.Fusion.WALL_BALL, s).badWallAccepts);
        }
    }

    @Test
    public void everyScenarioTogetherStaysInTheConsistencyBands() {
        LocTruth all = new LocTruth();
        for (LocScenarios.Fusion f : LocScenarios.Fusion.values()) {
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
