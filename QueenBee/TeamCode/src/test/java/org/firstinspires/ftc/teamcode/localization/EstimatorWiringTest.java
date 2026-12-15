package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.junit.Test;

/**
 * LOCALIZATION.md 12 against the real pinned estimator (M3-PLAN.md G23: every Kinetic setup comes from
 * {@link LocFixtures#estimator()}, built exactly as {@link QbLocalizer} builds it): XY mode's 10 rad heading std keeps
 * the heading; a 0.4 m error is refused as JUMP for {@code EST_RECOVER_FRAMES} frames and accepted after; a 4 deg heading
 * error alone is not refused; the field bounds refuse a pose 3 in past the wall; and through the localizer, a reset
 * jump moves nothing, the range layer skips the loop after a fold, and the time arguments come from the loop clock.
 */
public class EstimatorWiringTest {
    private static final double DEG = Math.PI / 180.0;
    private static final long MS = 1_000_000L;
    private static final int[] TAG = {35};

    /** An estimator fed 1 s of still odometry at (x, y, h) FTC inches, 50 Hz; returns the last odometry time. */
    private static long still(KineticPoseEstimator est, double x, double y, double h) {
        long t = 1_000_000_000L;
        for (int i = 0; i < 50; i++) {
            t += 20 * MS;
            est.addOdometry(x, y, h, t);
        }
        return t;
    }

    private static int vision(KineticPoseEstimator est, double x, double y, double h, long t, double sh) {
        est.visionTags(TAG, 1);
        return est.addVision(x, y, h, t - 30 * MS, 4, 40.0, 1.0, 0.6, 0.6, sh);
    }

    @Test
    public void builtAsTheLocalizerBuildsIt() {
        KineticPoseEstimator est = LocFixtures.estimator();
        assertEquals("Fused", est.name());
        KineticPoseEstimator live = new QbLocalizer(new LocFixtures.View()).estimator();
        assertEquals(est.toString(), live.toString());
    }

    @Test
    public void xyModeKeepsTheHeading() {
        KineticPoseEstimator est = LocFixtures.estimator();
        est.mode(KineticPoseEstimator.APPLY);
        long t = still(est, 10, 20, 0.5);
        assertEquals(KineticPoseEstimator.ACCEPTED, vision(est, 12, 20, 0.5 + 5 * DEG, t, 10.0));
        t += 20 * MS;
        est.addOdometry(10, 20, 0.5, t);
        assertEquals(0.5, est.heading(), 0.01 * DEG);
        assertTrue("the position moved toward the fix", est.x() > 10.5);
    }

    @Test
    public void aJumpIsRefusedUntilItRecurs() {
        KineticPoseEstimator est = LocFixtures.estimator();
        long t = still(est, 10, 20, 0.5);
        double err = 0.4 / FieldFrames.M_PER_IN; // about 16 in, over EST_MAX_JUMP_IN
        int frames = QbTuning.Loc.EST_RECOVER_FRAMES;
        for (int k = 0; k < frames; k++) {
            assertEquals("frame " + k, KineticPoseEstimator.JUMP, vision(est, 10 + err, 20, 0.5, t, 0.02));
            t += 20 * MS;
            est.addOdometry(10, 20, 0.5, t);
        }
        assertEquals(KineticPoseEstimator.ACCEPTED, vision(est, 10 + err, 20, 0.5, t, 0.02));
    }

    @Test
    public void aHeadingErrorAloneIsNotRefused() {
        KineticPoseEstimator est = LocFixtures.estimator();
        long t = still(est, 10, 20, 0.5);
        assertEquals(KineticPoseEstimator.ACCEPTED, vision(est, 10, 20, 0.5 + 4 * DEG, t, 0.02));
    }

    @Test
    public void theFieldBoundsRefuseAPoseThreeInchesPastTheWall() {
        KineticPoseEstimator est = LocFixtures.estimator();
        double half = FieldFrames.HALF_M / FieldFrames.M_PER_IN;
        long t = still(est, half - 4, 0, 0);
        assertEquals(KineticPoseEstimator.OUT_OF_FIELD, vision(est, half + 3, 0, 0, t, 0.02));
        assertEquals(KineticPoseEstimator.ACCEPTED, vision(est, half - 3.9, 0, 0, t, 0.02));
    }

    @Test
    public void aResetJumpMovesNothing() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(1.0, 1.0, 0.3).seedAtTruth().warm(5);
        double x = rig.pose.xM;
        double y = rig.pose.yM;
        double h = rig.pose.headingRad;
        rig.odoErrX = 0.7; // the Pinpoint re-zeroed: its reading jumps, the robot did not move
        rig.odoErrY = -0.4;
        rig.odoErrH = 1.1;
        rig.odo.resetCount++;
        rig.step(0.02);
        assertEquals(x, rig.pose.xM, 1e-9);
        assertEquals(y, rig.pose.yM, 1e-9);
        assertEquals(h, rig.pose.headingRad, 1e-9);
        rig.warm(5);
        assertEquals(x, rig.pose.xM, 1e-9);
        assertEquals(0, rig.loc.estimator().count(KineticPoseEstimator.JUMP));
    }

    @Test
    public void theRangeLayerSkipsTheLoopAfterAFold() {
        LocFixtures.Rig rig = new LocFixtures.Rig(new LocFixtures.View().setInt("EST_MODE", 1));
        rig.imuMode = true;
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed().warm(5);
        rig.x += 0.05; // the truth moved, the odometry did not: every frame corrects
        rig.ox0 += 0.05;
        int folds = 0;
        boolean foldLast = false;
        for (int i = 0; i < 40; i++) {
            rig.frame();
            rig.step(0.02);
            if (foldLast) {
                assertEquals("loop after a fold", 0, rig.loc.lastImuUpdates() + rig.loc.lastRangeUpdates());
            }
            foldLast = rig.loc.record(QbLocalizer.REC_FOLD).accepted;
            folds += foldLast ? 1 : 0;
        }
        assertTrue(folds > 0);
        assertEquals(0L, rig.loc.foldsMissed());
        assertEquals(rig.x, rig.pose.xM, 0.01);
    }

    @Test
    public void timeArgumentsComeFromTheLoopClock() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed().warm(5);
        rig.frame();
        rig.step(0.02);
        TagUpdate.Out out = rig.loc.tagOut();
        assertTrue(out.sent);
        long expected = rig.ll.readNs - (long) ((rig.ll.stalenessMs + rig.ll.captureLatencyMs
                + rig.ll.targetingLatencyMs) * MS);
        assertEquals(expected, out.captureNs, MS / 10);
        assertFalse(out.captureNs > rig.ctx.nowNs);
    }
}
