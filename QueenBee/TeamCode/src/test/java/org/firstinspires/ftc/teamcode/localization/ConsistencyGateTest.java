package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Kalman3;
import org.junit.Test;

/**
 * LOCALIZATION.md 7.4: the chi-square limits 9.0 (one value) and 11.8 (two values) at 99.7 %, applied by the range
 * layer; and a tag's {@code d2} is logged but never rejects while {@code TAG_D2_GATE_ENABLED} is false.
 */
public class ConsistencyGateTest {
    private final Kalman3 k3 = new Kalman3();
    private final PoseUncertainty u = new PoseUncertainty(k3);
    private final RangeLayer rl = new RangeLayer(u, k3);
    private final RangeLayer.Gate g = new RangeLayer.Gate();
    private final UpdateRecord rec = new UpdateRecord();

    private void seed() {
        rl.beginLoop(0, 0, 0);
        rl.seed(1, 1, 0);
        u.resetDiagonal(0.010, 0.010, 0.01);
    }

    @Test
    public void theLimitsAre9And11Point8() {
        assertEquals(9.0, WallUpdate.CHI2_1, 0.0);
        assertEquals(11.8, WallUpdate.CHI2_2, 0.0);
    }

    @Test
    public void oneValueAtTheLimit() {
        g.set(Double.POSITIVE_INFINITY, RejectReason.NONE, WallUpdate.CHI2_1, RejectReason.INCONSISTENT);
        double r = 0.004 * 0.004;
        double s = 0.010 * 0.010 + r;
        seed();
        assertTrue(rl.update1(0.99 * Math.sqrt(9.0 * s), 0, 1, 0, 0, r, g, rec));
        seed();
        assertFalse(rl.update1(1.01 * Math.sqrt(9.0 * s), 0, 1, 0, 0, r, g, rec));
        assertEquals(RejectReason.INCONSISTENT, rec.reason);
        assertTrue(rec.d2 > 9.0);
    }

    @Test
    public void twoValuesAtTheLimit() {
        g.set(Double.POSITIVE_INFINITY, RejectReason.NONE, WallUpdate.CHI2_2, RejectReason.INCONSISTENT);
        double r = 0.004 * 0.004;
        double[] r4 = {r, 0, 0, r};
        double s = 0.010 * 0.010 + r;
        double nu = Math.sqrt(11.8 * s / 2.0); // equal parts in x and y
        seed();
        assertTrue(rl.update2(0.99 * nu, 0.99 * nu, r4, 0, 0, g, rec));
        seed();
        assertFalse(rl.update2(1.01 * nu, 1.01 * nu, r4, 0, 0, g, rec));
        assertEquals(RejectReason.INCONSISTENT, rec.reason);
    }

    @Test
    public void aLogOnlyGateNeverRejects() {
        g.set(Double.POSITIVE_INFINITY, RejectReason.NONE, WallUpdate.CHI2_1, RejectReason.INCONSISTENT);
        g.chiLogOnly = true;
        seed();
        assertTrue(rl.update1(0.2, 0, 1, 0, 0, 1e-6, g, rec));
        assertTrue(rec.d2 > 100);
    }

    @Test
    public void aTagD2IsLoggedAndNeverRejectsWhileTheGateIsOff() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed();
        rig.warm(5);
        // the truth moved 100 mm, the odometry did not: a d2 far over the limit against the tight seed
        rig.x += 0.10;
        rig.ox0 += 0.10;
        rig.frame();
        rig.step(0.02);
        TagUpdate.Out out = rig.loc.tagOut();
        assertTrue("reason " + out.reason, out.sent);
        assertTrue("d2 " + out.d2, out.d2 > 14.2);
        assertTrue(out.reason != RejectReason.TAG_INCONSISTENT);
    }
}
