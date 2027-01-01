package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.junit.Test;

/**
 * A 0.3 s gap in accepted Pinpoint readings coasts without
 * PINPOINT_LOST; 1 s and 5 s gaps raise it; a pod fault raises it at once; on return the pose is re-seeded at the last
 * best pose plus the IMU's turn, at 0.3 m and 5 deg, the estimator is reset, the heading is SUSPECT, and the trust stays
 * below LOCKED until a fix.
 */
public class PinpointLossTest {
    private static final double DEG = Math.PI / 180.0;

    private static LocFixtures.Rig rig() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        return rig.at(1.2, 1.5, 0.4).seedAtTruth().warm(10);
    }

    /** {@code seconds} of refused readings; returns true if PINPOINT_LOST was raised. */
    private static boolean gap(LocFixtures.Rig rig, double seconds) {
        boolean lost = false;
        rig.odomOk = false;
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            rig.step(0.02);
            lost |= rig.sig.raised(LocSignals.EVT_PINPOINT_LOST);
        }
        return lost;
    }

    @Test
    public void aShortGapCoasts() {
        LocFixtures.Rig rig = rig();
        assertFalse(gap(rig, 0.3));
        assertFalse(rig.loc.pinpointLost());
        rig.odomOk = true;
        rig.warm(5);
        assertFalse(rig.pose.headingSuspect);
    }

    @Test
    public void longGapsAreLost() {
        for (double s : new double[] {1.0, 5.0}) {
            LocFixtures.Rig rig = rig();
            assertTrue(s + " s", gap(rig, s));
            assertTrue(rig.loc.pinpointLost());
        }
    }

    @Test
    public void aPodFaultIsLostAtOnce() {
        LocFixtures.Rig rig = rig();
        rig.odo.status = OdometryInputs.Status.FAULT_X_POD_NOT_DETECTED;
        rig.step(0.02);
        assertTrue(rig.sig.raised(LocSignals.EVT_PINPOINT_LOST));
        assertTrue(rig.loc.pinpointLost());
    }

    @Test
    public void theReturnReseedsWithTheImuTurnAndMarksTheHeadingSuspect() {
        LocFixtures.Rig rig = rig();
        double x = rig.pose.xM;
        double y = rig.pose.yM;
        double h = rig.pose.headingRad;
        double driver = rig.loc.views().driverHeadingRad();
        rig.odomOk = false;
        gap(rig, 1.0);
        rig.h += 30 * DEG; // the robot turned while the Pinpoint was out; the IMU saw it
        rig.odoErrX = 0.3; // and the Pinpoint comes back re-zeroed somewhere else
        rig.odoErrH = -1.0;
        rig.odomOk = true;
        boolean back = false;
        for (int i = 0; i < 20 && !back; i++) {
            rig.step(0.02);
            back = rig.sig.raised(LocSignals.EVT_PINPOINT_BACK);
        }
        assertTrue(back);
        assertFalse(rig.loc.pinpointLost());
        assertEquals(x, rig.pose.xM, 1e-6);
        assertEquals(y, rig.pose.yM, 1e-6);
        assertEquals(LocFixtures.wrap(h + 30 * DEG), rig.pose.headingRad, 1e-6);
        assertTrue(rig.pose.headingSuspect);
        assertEquals("Pedro's view", x, rig.loc.views().pedroXM(), 1e-6);
        assertEquals(LocFixtures.wrap(h + 30 * DEG), rig.loc.views().pedroHeadingRad(), 1e-6);
        assertEquals("the driver's heading", LocFixtures.wrap(driver + 30 * DEG), rig.loc.views().driverHeadingRad(), 1e-6);
        assertEquals(0.3, rig.loc.uncertainty().sigmaXM(), 0.01);
        assertEquals(5 * DEG, rig.loc.uncertainty().sigmaHeadingRad(), 0.2 * DEG);
        assertTrue(rig.pose.trust != Trust.LOCKED && rig.pose.trust != Trust.COASTING);
        rig.warm(10);
        assertTrue(rig.pose.trust != Trust.LOCKED && rig.pose.trust != Trust.COASTING);
        assertTrue(rig.pose.headingSuspect);
    }
}
