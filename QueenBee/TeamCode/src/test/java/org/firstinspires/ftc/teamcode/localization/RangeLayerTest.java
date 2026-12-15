package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Angles;
import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.junit.Test;

/**
 * LOCALIZATION.md 7.1, 7.3, 12.3, and 18.1: {@code T} (the seed arithmetic of M1's {@code OdometryOnlyPose}),
 * corrections turn about the robot, an APPLY fold moves {@code T} by exactly the estimator's correction and blocks the
 * next loop's range updates, a reset jump keeps the best pose, and nothing applies before a seed.
 */
public class RangeLayerTest {
    private final Kalman3 k3 = new Kalman3();
    private final PoseUncertainty u = new PoseUncertainty(k3);
    private final RangeLayer rl = new RangeLayer(u, k3);
    private final RangeLayer.Gate open = new RangeLayer.Gate();
    private final UpdateRecord rec = new UpdateRecord();

    public RangeLayerTest() {
        open.set(Double.POSITIVE_INFINITY, RejectReason.NONE, Double.POSITIVE_INFINITY, RejectReason.NONE);
    }

    @Test
    public void theSeedIsM1sArithmetic() {
        double ox = 0.123;
        double oy = -0.456;
        double oh = 0.789;
        rl.beginLoop(ox, oy, oh);
        rl.seed(1.5, 2.0, -2.9);
        double offH = Angles.normalize(-2.9 - oh);
        double c = StrictMath.cos(offH);
        double s = StrictMath.sin(offH);
        double offX = 1.5 - (c * ox - s * oy);
        double offY = 2.0 - (s * ox + c * oy);
        rl.beginLoop(0.5, 0.25, 1.0);
        assertEquals(offX + c * 0.5 - s * 0.25, rl.bestX(), 0.0);
        assertEquals(offY + s * 0.5 + c * 0.25, rl.bestY(), 0.0);
        assertEquals(Angles.normalize(1.0 + offH), rl.bestH(), 0.0);
    }

    @Test
    public void correctionsTurnAboutTheRobot() {
        rl.beginLoop(0, 0, 0);
        rl.seed(1, 1, 0);
        rl.correct(0.01, -0.02, 0.1);
        assertEquals(1.01, rl.bestX(), 1e-12);
        assertEquals(0.98, rl.bestY(), 1e-12);
        assertEquals(0.1, rl.bestH(), 1e-12);
        // a later odometry move of 1 m along x goes 0.1 rad off x: T turned about the robot
        rl.beginLoop(1, 0, 0);
        assertEquals(1.01 + Math.cos(0.1), rl.bestX(), 1e-12);
        assertEquals(0.98 + Math.sin(0.1), rl.bestY(), 1e-12);
    }

    @Test
    public void anApplyFoldMovesTByTheCorrectionAndBlocksTheNextLoop() {
        rl.beginLoop(0.3, 0.2, 0.1);
        rl.seed(1, 1, 0.5);
        u.resetDiagonal(0.05, 0.05, 0.05);
        double bx = rl.bestX();
        double by = rl.bestY();
        double bh = rl.bestH();
        rl.foldEstimatorCorrection(0.012, -0.007, 0.003);
        assertEquals(bx + 0.012, rl.bestX(), 1e-15);
        assertEquals(by - 0.007, rl.bestY(), 1e-15);
        assertEquals(bh + 0.003, rl.bestH(), 1e-15);
        rl.beginLoop(0.3, 0.2, 0.1);
        assertTrue(rl.blockedThisLoop());
        assertFalse(rl.update1(0.05, 0, 1, 0, 0, 1e-4, open, rec)); // never in the same loop as a fold
        rl.beginLoop(0.3, 0.2, 0.1);
        assertFalse(rl.blockedThisLoop());
        assertTrue(rl.update1(0.05, 0, 1, 0, 0, 1e-4, open, rec));
    }

    @Test
    public void aResetJumpKeepsTheBestPose() {
        rl.beginLoop(0.5, 0.5, 0.2);
        rl.seed(2, 1, 1);
        double bx = rl.bestX();
        double by = rl.bestY();
        double bh = rl.bestH();
        rl.beginLoop(0, 0, 0); // the Pinpoint re-zeroed
        rl.absorbOdometryJump(bx, by, bh);
        assertEquals(bx, rl.bestX(), 1e-12);
        assertEquals(by, rl.bestY(), 1e-12);
        assertEquals(bh, rl.bestH(), 1e-12);
    }

    @Test
    public void nothingAppliesBeforeASeedAndGatesRefuse() {
        rl.beginLoop(0, 0, 0);
        assertFalse(rl.update1(0.01, 0, 1, 0, 0, 1e-4, open, rec));
        rl.seed(1, 1, 0);
        u.resetDiagonal(0.05, 0.05, 0.05);
        RangeLayer.Gate g = new RangeLayer.Gate();
        g.set(0.030, RejectReason.OUTSIDE_GATE, 9.0, RejectReason.INCONSISTENT);
        assertFalse(rl.update1(0.04, 0, 1, 0, 0, 1e-4, g, rec));
        assertEquals(RejectReason.OUTSIDE_GATE, rec.reason);
        assertTrue(rl.update1(0.02, 0, 1, 0, 0, 1e-4, g, rec));
        assertEquals(1, rl.updatesThisLoop());
        assertEquals(rec.dxM, rl.loopDxM(), 0.0);
    }
}
