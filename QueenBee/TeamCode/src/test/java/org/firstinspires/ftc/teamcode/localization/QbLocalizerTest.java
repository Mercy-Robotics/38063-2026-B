package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * LOCALIZATION.md 4, 5, and 16 (M3-PLAN.md 1.1): with every source switched off the fused pose is M1's
 * {@link OdometryOnlyPose} bit for bit; the seed lands on the first accepted reading; a held reading holds the pose;
 * the IMU heading mode pulls the heading (5d); tag fixes lock the trust; the views and drift meter run every loop.
 */
public class QbLocalizerTest {
    private static final double DEG = Math.PI / 180.0;

    /** Drives the truth along a curve with uneven loop periods; {@code check} runs after each loop. */
    private interface Check {
        void after(LocFixtures.Rig rig, int i);
    }

    private static void drive(LocFixtures.Rig rig, int loops, Check check) {
        for (int i = 0; i < loops; i++) {
            double dt = 0.010 + 0.005 * (i % 11);
            double v = 0.6 * StrictMath.sin(i * 0.013);
            double w = 1.2 * StrictMath.cos(i * 0.007);
            rig.x += v * StrictMath.cos(rig.h) * dt;
            rig.y += v * StrictMath.sin(rig.h) * dt;
            rig.h = LocFixtures.wrap(rig.h + w * dt);
            rig.odoErrX += 1e-4 * StrictMath.sin(i * 0.1); // odometry drift: the sources would correct it
            rig.frame();
            rig.step(dt);
            check.after(rig, i);
        }
    }

    @Test
    public void allSourcesOffIsOdometryOnlyPoseBitForBit() {
        LocFixtures.Rig rig = new LocFixtures.Rig(new LocFixtures.View().sourcesOff());
        rig.wallsOn = true;
        rig.at(1.0, 1.2, 2.9).seedAtTruth().hivesConfirmed();
        OdometryOnlyPose m1 = new OdometryOnlyPose();
        m1.requestSeed(rig.x, rig.y, rig.h);
        drive(rig, 3000, (r, i) -> {
            m1.update(r.odo, r.ctx);
            assertEquals("x at loop " + i, m1.xM(), r.pose.xM, 0.0);
            assertEquals("y at loop " + i, m1.yM(), r.pose.yM, 0.0);
            assertEquals("h at loop " + i, m1.headingRad(), r.pose.headingRad, 0.0);
            assertFalse(r.loc.tagOut().sent);
            assertEquals(0, r.loc.lastRangeUpdates() + r.loc.lastAnchorUpdates());
        });
    }

    @Test
    public void theSeedLandsOnTheFirstAcceptedReadingAndAHeldReadingHolds() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(0.5, 0.6, 0.0);
        rig.odomOk = false;
        rig.seedAtTruth().warm(3);
        assertFalse(rig.loc.rangeLayer().seeded());
        rig.odomOk = true;
        rig.step(0.02);
        assertTrue(rig.loc.rangeLayer().seeded());
        assertEquals(0.5, rig.pose.xM, 1e-12);
        rig.odomOk = false;
        rig.x += 0.1; // refused readings: the pose holds
        rig.warm(5);
        assertEquals(0.5, rig.pose.xM, 1e-12);
        rig.odomOk = true;
        rig.step(0.02);
        assertEquals(0.6, rig.pose.xM, 1e-9);
    }

    @Test
    public void imuModePullsTheHeading() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.imuMode = true;
        rig.at(1.0, 1.0, 0.5).seedAtTruth().warm(2);
        rig.odoErrH = 3 * DEG; // the Pinpoint heading is off; the IMU is right
        rig.warm(100);
        assertEquals(0.5, rig.pose.headingRad, 0.5 * DEG);
        assertTrue(rig.loc.lastImuUpdates() == 1);
        assertEquals(PoseState.HeadingSource.IMU, rig.pose.headingSource);
    }

    @Test
    public void tagFixesLockTheTrustAndTheViewsFollow() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed().warm(5);
        for (int i = 0; i < 20; i++) {
            rig.frame();
            rig.step(0.02);
        }
        assertEquals(Trust.LOCKED, rig.pose.trust);
        assertTrue(rig.pose.fixAgeS < 0.1);
        assertEquals(rig.pose.xM, rig.loc.views().pedroXM(), 0.01);
        assertTrue(rig.loc.driftMeter().fixCoverage() > 0.0);
        assertEquals(UpdateRecord.SOURCE_TAG, rig.loc.record(QbLocalizer.REC_TAG).source);
    }
}
