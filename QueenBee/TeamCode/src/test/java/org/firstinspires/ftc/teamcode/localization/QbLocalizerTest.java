package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.game.TagMap;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The whole localizer: sources off, the seed, held readings, the IMU heading mode, and tag fixes. */
public class QbLocalizerTest {
    private static final double DEG = Math.PI / 180.0;

    /** Runs after each loop of {@link #drive}. */
    private interface Check {
        void after(LocFixtures.Rig rig, int i);
    }

    /** Drives the truth along a curve with uneven loop periods. */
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
    public void withEverySourceOffThePoseIsOdometryOnlyBitForBit() {
        LocFixtures.Rig rig = new LocFixtures.Rig(new LocFixtures.View().sourcesOff());
        rig.wallsOn = true;
        rig.at(1.0, 1.2, 2.9).seedAtTruth().hivesConfirmed();
        OdometryOnlyPose plain = new OdometryOnlyPose();
        plain.requestSeed(rig.x, rig.y, rig.h);
        drive(rig, 3000, (r, i) -> {
            plain.update(r.odo);
            assertEquals("x at loop " + i, plain.xM(), r.pose.xM, 0.0);
            assertEquals("y at loop " + i, plain.yM(), r.pose.yM, 0.0);
            assertEquals("h at loop " + i, plain.headingRad(), r.pose.headingRad, 0.0);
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
        assertEquals(1, rig.loc.lastImuUpdates());
        assertEquals(PoseState.HeadingSource.IMU, rig.pose.headingSource);
    }

    /** After a heading trip, positions alone never bring LOCKED back; a tag fit with its own heading does. */
    @Test
    public void onlyAFullFitConfirmsTheHeadingAfterATrip() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed().warm(5);
        for (int i = 0; i < 20; i++) {
            rig.frame();
            rig.step(0.02);
        }
        assertEquals(Trust.LOCKED, rig.pose.trust);
        rig.imuMode = true;
        rig.prepare(0.02);
        rig.sig.raise(LocSignals.EVT_HEADING_DISAGREE);
        rig.run();
        rig.camera.onlyMask = TagMap.bit(35);
        int fixes = 0;
        for (int i = 0; i < 20; i++) {
            rig.frame();
            rig.step(0.02);
            fixes += rig.loc.tagOut().accepted ? 1 : 0;
            assertTrue("frame " + i + " " + rig.pose.trust, rig.pose.trust != Trust.LOCKED);
        }
        assertTrue("positions were used: " + fixes, fixes > 10);
        rig.camera.onlyMask = 0;
        for (int i = 0; i < 20; i++) {
            rig.frame();
            rig.step(0.02);
        }
        assertEquals(Trust.LOCKED, rig.pose.trust);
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
        assertEquals(UpdateRecord.SOURCE_TAG, rig.loc.record(QbLocalizer.REC_TAG).source);
    }
}
