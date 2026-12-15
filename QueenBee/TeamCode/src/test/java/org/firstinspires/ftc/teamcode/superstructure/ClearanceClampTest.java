package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.ClearanceMap;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * ClearanceClamp (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 10.5): two-way over ClearanceMap (a lift move checks the
 * shovel's pose and, while it may be moving, its commanded pose; a turret or hood move checks the lift now and its
 * command), the farthest passing grid point inside the window, and it fails closed (NaN input = hold).
 */
public class ClearanceClampTest {
    private static final double HOOD = Math.toRadians(60.0);
    private static final double LOW = 0.002;
    private final ClearanceClamp c = new ClearanceClamp();

    @Test
    public void theStepsMatchTheMap() {
        assertEquals(Math.toRadians(ClearanceMap.TURRET_STEP_DEG), ClearanceClamp.TURRET_STEP_RAD, 1e-12);
        assertEquals(Math.toRadians(ClearanceMap.HOOD_STEP_DEG), ClearanceClamp.HOOD_STEP_RAD, 1e-12);
        assertEquals(ClearanceMap.TURRET_MIN_DEG, QbConfig.Turret.ZERO_STOP_DEG, 0.0);
    }

    @Test
    public void aFreeMoveGoesStraightToTheTarget() {
        assertEquals(0.01, c.clampLift(0.01, LOW, 0.0, HOOD, ShovelPose.STOW, ShovelPose.STOW), 0.0);
        assertEquals(0.3, c.clampTurret(0.3, 0.0, LOW, Double.NaN, HOOD, ShovelPose.STOW), 0.0);
        assertEquals(HOOD + 0.05, c.clampHood(HOOD + 0.05, HOOD, LOW, Double.NaN, 0.0, ShovelPose.STOW), 0.0);
        assertEquals(LOW, c.clampLift(LOW, LOW, 0.0, HOOD, ShovelPose.STOW, null), 0.0);
    }

    @Test
    public void theWindowLimitsOneLoopsMove() {
        double far = 0.14;
        double got = c.clampLift(far, LOW, 0.0, HOOD, ShovelPose.STOW, ShovelPose.STOW);
        assertEquals(LOW + ClearanceClamp.LIFT_WINDOW * ClearanceMap.LIFT_STEP_M, got, 1e-12);
        double t = c.clampTurret(3.0, 0.0, LOW, Double.NaN, HOOD, ShovelPose.STOW);
        assertEquals(ClearanceClamp.TURRET_WINDOW * ClearanceClamp.TURRET_STEP_RAD, t, 1e-12);
    }

    @Test
    public void theLiftStaysDownWhileTheShovelIsOut() {
        for (ShovelPose p : ShovelPose.values()) {
            double got = c.clampLift(0.1, LOW, 0.0, HOOD, p, p);
            if (p.isOut()) {
                assertTrue(p + " holds the lift inside CI-1", got <= 0.005 + ClearanceMap.LIFT_SNAP_M + 1e-9);
                assertTrue(p.name(), ClearanceMap.allowed(got, 0.0, HOOD, p.clearance(), ClearanceClamp.VISOR));
            } else {
                assertTrue(p.name(), got > 0.01);
            }
        }
    }

    @Test
    public void aShovelOnItsWayOutHoldsTheLiftDown() {
        double got = c.clampLift(0.1, LOW, 0.0, HOOD, ShovelPose.STOW, ShovelPose.DRAIN);
        assertTrue(got <= 0.005 + ClearanceMap.LIFT_SNAP_M + 1e-9);
        assertTrue(ClearanceMap.allowed(got, 0.0, HOOD, ClearanceMap.Shovel.DRAIN, ClearanceClamp.VISOR));
    }

    @Test
    public void theLiftMayAlwaysMoveTowardClearance() {
        double got = c.clampLift(LOW, 0.1, 0.0, HOOD, ShovelPose.STOW, ShovelPose.DRAIN);
        assertTrue("down toward the shovel's clearance", got < 0.1);
    }

    @Test
    public void theShovelGoesOutOnlyWithTheLiftDown() {
        assertTrue(c.shovelAllowed(ShovelPose.DRAIN, ShovelPose.STOW, LOW, LOW, 0.0, HOOD));
        assertFalse(c.shovelAllowed(ShovelPose.DRAIN, ShovelPose.STOW, 0.05, 0.05, 0.0, HOOD));
        assertFalse("the lift's command counts", c.shovelAllowed(ShovelPose.SWEEP, ShovelPose.STOW, LOW, 0.05, 0.0,
                HOOD));
        assertTrue(c.shovelAllowed(ShovelPose.GATE, ShovelPose.STOW, 0.05, 0.05, 0.0, HOOD));
        assertFalse("coming in sweeps too", c.shovelAllowed(ShovelPose.STOW, ShovelPose.DRAIN, 0.05, 0.05, 0.0, HOOD));
    }

    @Test
    public void itFailsClosed() {
        assertTrue(Double.isNaN(c.clampLift(Double.NaN, LOW, 0.0, HOOD, ShovelPose.STOW, null)));
        assertTrue(Double.isNaN(c.clampLift(0.1, Double.NaN, 0.0, HOOD, ShovelPose.STOW, null)));
        assertTrue(Double.isNaN(c.clampLift(0.1, LOW, Double.NaN, HOOD, ShovelPose.STOW, null)));
        assertTrue(Double.isNaN(c.clampLift(0.1, LOW, 0.0, HOOD, null, null)));
        assertTrue(Double.isNaN(c.clampTurret(0.1, 0.0, Double.NaN, Double.NaN, HOOD, ShovelPose.STOW)));
        assertTrue(Double.isNaN(c.clampTurret(Double.POSITIVE_INFINITY, 0.0, LOW, Double.NaN, HOOD,
                ShovelPose.STOW)));
        assertTrue(Double.isNaN(c.clampHood(HOOD, HOOD, LOW, Double.NaN, Double.NaN, ShovelPose.STOW)));
        assertFalse(c.shovelAllowed(ShovelPose.STOW, null, LOW, LOW, 0.0, HOOD));
        assertFalse(c.shovelAllowed(ShovelPose.STOW, ShovelPose.STOW, Double.NaN, LOW, 0.0, HOOD));
    }

    @Test
    public void offTheGridIsRefused() {
        double t = c.clampTurret(Math.toRadians(260.0), Math.toRadians(195.0), LOW, Double.NaN, HOOD,
                ShovelPose.STOW);
        assertTrue("never past the +200 deg stop", t <= Math.toRadians(200.0) + 1e-9);
        double h = c.clampHood(Math.toRadians(20.0), Math.toRadians(46.0), LOW, Double.NaN, 0.0, ShovelPose.STOW);
        assertTrue(h >= Math.toRadians(45.0) - 1e-9);
    }

    @Test
    public void checksAreCountedPerLoop() {
        c.beginLoop();
        c.clampLift(0.14, LOW, 0.0, HOOD, ShovelPose.STOW, ShovelPose.GATE);
        assertTrue(c.checks() > 0);
        int n = c.checks();
        c.beginLoop();
        assertEquals(0, c.checks());
        assertTrue(c.maxChecks() >= n);
    }
}
