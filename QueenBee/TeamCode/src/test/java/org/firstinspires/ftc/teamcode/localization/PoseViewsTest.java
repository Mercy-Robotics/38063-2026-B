package org.firstinspires.ftc.teamcode.localization;

import com.kinetic.KineticPoseEstimator;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * LOCALIZATION.md 11 (the slew test): the Pedro view never moves faster than 0.0508 m/s and 5 deg/s times {@code dt}
 * beyond the odometry's own motion at any loop period from 10 to 60 ms; it converges; it snaps only between paths;
 * the solver view (the best pose) is unslewed; the driver heading never changes on tag, wall, or anchor updates.
 */
public class PoseViewsTest {
    private static final double DEG = Math.PI / 180.0;

    @Test
    public void theSlewBoundHoldsAtEveryLoopPeriodAndConverges() {
        for (int ms = 10; ms <= 60; ms += 10) {
            double dt = ms * 1e-3;
            PoseViews v = new PoseViews();
            v.update(1.0, 1.0, 0.0, 0, 0, 0, 0, 0, dt, true, 0);
            double px = v.pedroXM();
            double py = v.pedroYM();
            double ph = v.pedroHeadingRad();
            // the best pose jumps 100 mm and 4 deg (a tag fix) while Pedro follows a path: no snap, a slew
            for (int i = 0; i < (int) (4.0 / dt); i++) {
                v.update(1.1, 1.0, 4 * DEG, 0, 0, 0, 0, 0, dt, true, 0);
                assertFalse(v.snappedThisLoop());
                double step = Math.hypot(v.pedroXM() - px, v.pedroYM() - py);
                assertTrue("step " + step + " at " + ms + " ms", step <= 0.0508 * dt + 1e-12);
                assertTrue(Math.abs(v.pedroHeadingRad() - ph) <= 5 * DEG * dt + 1e-12);
                px = v.pedroXM();
                py = v.pedroYM();
                ph = v.pedroHeadingRad();
            }
            assertEquals(1.1, v.pedroXM(), 1e-9);
            assertEquals(4 * DEG, v.pedroHeadingRad(), 1e-9);
        }
    }

    @Test
    public void theViewFollowsTheOdometryWithoutLag() {
        PoseViews v = new PoseViews();
        v.update(1.0, 1.0, 0.0, 0, 0, 0, 0, 0, 0.02, true, 0);
        v.update(1.5, 1.0, 0.0, 0.5, 0, 0, 0.5, 0, 0.02, true, 0); // driven 0.5 m: no slew needed
        assertEquals(1.5, v.pedroXM(), 1e-12);
        assertEquals(0.5, v.pedroVxMps(), 1e-12);
    }

    @Test
    public void itSnapsOnlyBetweenPaths() {
        PoseViews v = new PoseViews();
        v.update(1.0, 1.0, 0.0, 0, 0, 0, 0, 0, 0.02, false, 0);
        v.update(1.2, 1.0, 0.0, 0, 0, 0, 0, 0, 0.02, true, 0); // 200 mm while following: slew
        assertFalse(v.snappedThisLoop());
        v.update(1.2, 1.0, 0.0, 0, 0, 0, 0, 0, 0.02, false, 0); // between paths: snap
        assertTrue(v.snappedThisLoop());
        assertEquals(1.2, v.pedroXM(), 0.0);
        v.update(1.25, 1.0, 0.0, 0, 0, 0, 0, 0, 0.02, false, 0); // 50 mm: under the 0.15 m snap, slew
        assertFalse(v.snappedThisLoop());
        v.update(1.25, 1.0, 6 * DEG, 0, 0, 0, 0, 0, 0.02, false, 0); // 6 deg: snap
        assertTrue(v.snappedThisLoop());
    }

    @Test
    public void theDriverHeadingFollowsOnlyItsSource() {
        PoseViews v = new PoseViews();
        v.setDriverForward(Math.PI, 0.3); // INIT confirm: field heading pi while the odometry reads 0.3
        v.update(1, 1, Math.PI, 0, 0, 0.3, 0, 0, 0.02, false, 0.3);
        assertEquals(Math.PI, Math.abs(v.driverHeadingRad()), 1e-12);
        v.update(1.3, 0.8, 2.0, 0, 0, 0.4, 0, 0, 0.02, false, 0.4); // a big best-pose change: driver sees only 0.1
        assertEquals(LocFixtures.wrap(Math.PI + 0.1), v.driverHeadingRad(), 1e-12);
    }

    @Test
    public void inTheLoopTagsDoNotMoveTheDriverHeadingAndTheSolverViewIsUnslewed() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed();
        rig.loc.setEstimatorMode(KineticPoseEstimator.APPLY); // APPLY: corrections reach T
        rig.loc.setPedroFollowing(true);
        rig.warm(5);
        double driver0 = rig.loc.views().driverHeadingRad();
        rig.x += 0.05;
        rig.ox0 += 0.05;
        rig.h += 2 * DEG;
        rig.oh0 += 2 * DEG; // the truth moved and turned, the odometry did not
        double before = rig.pose.xM;
        boolean moved = false;
        for (int i = 0; i < 40; i++) {
            rig.frame();
            rig.step(0.02);
            assertEquals(driver0, rig.loc.views().driverHeadingRad(), 0.0);
            moved |= Math.abs(rig.pose.xM - before) > 0.01;
        }
        assertTrue("the best pose took the tag correction", moved);
        assertTrue("the Pedro view is slewing behind it", Math.abs(rig.pose.xM - rig.loc.views().pedroXM()) > 0.005
                || Math.abs(rig.loc.views().pedroXM() - before) <= 0.0508 * 0.8 + 1e-9);
    }
}
