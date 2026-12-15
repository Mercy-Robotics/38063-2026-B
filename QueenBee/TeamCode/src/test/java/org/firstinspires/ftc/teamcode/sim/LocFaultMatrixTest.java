package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

/**
 * The localization fault runs (LOCALIZATION.md 18.2 "Fault runs", ARCHITECTURE.md 18 "Faults"; M3-PLAN.md 6): Pinpoint
 * runtime loss of 0.3, 1, and 5 s with return, a reset jump, a Limelight loss, and a turret zero loss, each on the L
 * route driven back and forth with tags in view, 3 seeds. Pass [est]: never a turn in place; the robot either holds
 * with exactly 0 drive power and a named reason or keeps the error inside the match band (80 mm p95) and back under
 * 30 mm p95 within 3 s of the fault's end; a reset jump moves the fused pose by under 0.5 in. Gated until CORE phase B
 * ({@code LocSimGate.WIRED}, G15). M3 review finding 3: a 0.3 s loss is a coast (6.2), so it must end with no hold and
 * the route driven on after it; a longer loss may end held only for a loss reason (PINPOINT_LOST, POSE_UNTRUSTED,
 * ODOM_UNRELIABLE, HEADING_SUSPECT), never for the rest of AUTO by a latch.
 */
public class LocFaultMatrixTest {
    static final int SEEDS = 3;
    static final double FAULT_AFTER_START_S = 3.0;
    static final double RUN_S = 16.0;

    @Before
    public void gate() {
        Assume.assumeTrue("LocSimGate.WIRED (CORE phase B)", LocTruth.wired());
    }

    private interface Fault {
        /** Schedules the fault at {@code atS}; returns when it ends (s). */
        double inject(SimWorld w, double atS);
    }

    /** The holds a Pinpoint loss may end in (all of them clear when the cause clears). */
    private static final java.util.List<String> LOSS_HOLDS = java.util.Arrays.asList("PINPOINT_LOST", "POSE_UNTRUSTED",
            "ODOM_UNRELIABLE", "HEADING_SUSPECT");

    private static void check(String name, Fault fault) {
        check(name, fault, 0.030);
    }

    private static void check(String name, Fault fault, double afterBoundM) {
        check(name, fault, afterBoundM, null);
    }

    /**
     * {@code afterBoundM}: the p95 position error bound 3 to 6 s after the fault ends. {@code holds}: null for any named
     * hold, empty for "must not end held", else the reasons a hold may have.
     */
    private static void check(String name, Fault fault, double afterBoundM, java.util.List<String> holds) {
        for (long seed = 1; seed <= SEEDS; seed++) {
            Scenarios.LocRun run = Scenarios.locRoute(new SimWorld.Options().seed(seed), Scenarios.lShape(), true,
                    new SimKineticPort());
            SimWorld w = run.world();
            double at = Scenarios.LocRun.startS(Scenarios.INIT_LOOPS) + FAULT_AFTER_START_S;
            double end = fault.inject(w, at);
            Scenarios.runAuto(run, RUN_S);
            String what = name + " seed " + seed;
            assertFalse(what + ": turned in place", run.truth.turnedInPlace);
            if (run.probe.driveHold) {
                assertTrue(what + ": a hold has exactly 0 drive power", run.drivePowerZero);
                assertFalse(what + ": a hold names its reason", "NONE".equals(run.probe.holdReason));
                assertTrue(what + ": held for " + run.probe.holdReason, holds == null || holds.contains(run.probe.holdReason));
                assertFalse(what + ": a loss never holds for the rest of AUTO",
                        holds != null && run.runner.robot.state().loc.holdLatched);
                continue;
            }
            if (holds != null) {
                double before = run.distAt(end);
                double last = run.distM.at(run.distM.count() - 1);
                assertTrue(what + ": the route is driven on after the fault (" + (last - before) + " m)",
                        last - before > 1.0);
            }
            assertTrue(what + ": p95 " + run.truth.posErr.quantile(0.95), run.truth.posErr.quantile(0.95) <= 0.080);
            double after = run.errP95(end + 3.0, end + 6.0);
            assertTrue(what + ": p95 3 s after the fault " + after, after <= afterBoundM);
        }
    }

    @Test
    public void pinpointLoss300msWithReturn() {
        check("loss 0.3 s", (w, at) -> {
            w.at(at, () -> w.pinpoint.injectLoss(0.3));
            return at + 0.3;
        }, 0.030, java.util.Collections.emptyList());
    }

    @Test
    public void pinpointLoss1sWithReturn() {
        check("loss 1 s", (w, at) -> {
            w.at(at, () -> w.pinpoint.injectLoss(1.0));
            return at + 1.0;
        }, 0.030, LOSS_HOLDS);
    }

    @Test
    public void pinpointLoss5sWithReturn() {
        check("loss 5 s", (w, at) -> {
            w.at(at, () -> w.pinpoint.injectLoss(5.0));
            return at + 5.0;
        }, 0.030, LOSS_HOLDS);
    }

    @Test
    public void resetJumpIsAbsorbed() {
        for (long seed = 1; seed <= SEEDS; seed++) {
            Scenarios.LocRun run = Scenarios.locRoute(new SimWorld.Options().seed(seed), Scenarios.lShape(), true,
                    new SimKineticPort());
            SimWorld w = run.world();
            double at = Scenarios.LocRun.startS(Scenarios.INIT_LOOPS) + FAULT_AFTER_START_S;
            w.at(at, () -> w.pinpoint.requestReset());
            Scenarios.runAuto(run, RUN_S);
            assertFalse(run.truth.turnedInPlace);
            assertTrue("seed " + seed + ": the reset landed", run.runner.parts.odometry.resetCount >= 1);
            assertTrue("seed " + seed + ": no fused jump over 0.5 in: " + run.maxJumpM, run.maxJumpM <= 0.0127);
        }
    }

    @Test
    public void limelightLossCoasts() {
        check("Limelight loss", (w, at) -> {
            w.tagCamera.reboot(at, at + 5.0);
            return at + 5.0;
        });
    }

    @Test
    public void turretZeroLossIsCaughtOrHarmless() {
        // LOCALIZATION 8.9: a turret zero error b is let in as a heading bias (FULL fixes pull the fused heading toward
        // true + b, and the aim cancels it because the camera and the shooter share the turret), so the field position
        // drifts while driving until the turret zero check or a re-home catches it. The bound after the fault is the
        // 18.2 band (80 mm), not the clean-fix 30 mm.
        check("turret zero loss", (w, at) -> {
            w.at(at, () -> w.turretZeroLoss(StrictMath.toRadians(5.0)));
            return at;
        }, 0.080);
    }

    @Test
    public void faultsAreReallyInjected() {
        // The plant side of the matrix: the loss and the reset reach the robot's inputs.
        Scenarios.LocRun run = Scenarios.locRoute(new SimWorld.Options().seed(1), Scenarios.lShape(), true,
                new SimKineticPort());
        SimWorld w = run.world();
        double at = Scenarios.LocRun.startS(Scenarios.INIT_LOOPS) + 1.0;
        w.at(at, () -> w.pinpoint.injectLoss(1.0));
        run.loops(Scenarios.INIT_LOOPS);
        run.start();
        run.runToS(at + 0.5);
        assertEquals(OdometryInputs.Status.NOT_READY,
                run.runner.robot.inputs().odometry.status);
    }
}
