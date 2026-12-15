package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.5 and 18.1, TEST-PLAN.md 4.7 ({@code TiltWatchTest}, M3-PLAN.md 1.1): a bump starts a 0.5 s burst,
 * TILTED with hysteresis, a silent IMU in a burst is TILT_UNKNOWN (never LEVEL), the tilt factor, and burst requests from
 * other owners.
 */
public class TiltWatchTest {
    private SpinFixtures.Trace t;
    private TiltWatch tw;
    private int requests;
    /** The IMU slot logic: every loop while a burst is wanted, the paced slot otherwise. */
    private boolean slotFollowsBurst = true;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        t.imuEvery = 25;
        tw = new TiltWatch(SpinFixtures.view());
    }

    private void loop(boolean bump) {
        if (slotFollowsBurst) {
            t.imuEvery = tw.burstWanted() ? 1 : 25;
        }
        t.step();
        tw.process(t.imu, bump, requests, t.ctx, t.sig);
    }

    private void seconds(double s) {
        int n = (int) Math.round(s / t.loopS);
        for (int i = 0; i < n; i++) {
            loop(false);
        }
    }

    @Test
    public void aBumpStartsAHalfSecondBurst() {
        seconds(1.0);
        assertFalse(tw.burstWanted());
        loop(true);
        assertTrue(tw.burstWanted());
        assertTrue(t.sig.burstWanted);
        assertTrue(tw.out().bumpEvent);
        seconds(0.46);
        assertTrue("on for 0.5 s", tw.burstWanted());
        seconds(0.06);
        assertFalse("off after 0.5 s level", tw.burstWanted());
        assertEquals(TiltState.LEVEL, tw.out().state);
    }

    @Test
    public void aVelocityStepIsABump() {
        t.step();
        assertFalse(tw.bump(t.odo, true));
        t.step();
        t.odo.vxMmPerS = 500.0; // 0.5 m/s in 20 ms: 25 m/s^2
        assertTrue(tw.bump(t.odo, true));
        t.step();
        t.odo.vxMmPerS = 510.0;
        assertFalse(tw.bump(t.odo, true));
        t.step();
        t.odo.omegaRadPerS = 2.0; // 100 rad/s^2
        assertTrue(tw.bump(t.odo, true));
        t.step();
        t.odo.vxMmPerS = -3000.0;
        assertFalse("a refused reading is never a bump", tw.bump(t.odo, false));
    }

    @Test
    public void tiltedWithHysteresis() {
        loop(true);
        t.pitchRad = Math.toRadians(2.5);
        seconds(0.1);
        assertEquals(TiltState.TILTED, tw.out().state);
        assertEquals(TiltState.TILTED, t.sig.tiltState);
        t.pitchRad = Math.toRadians(1.5); // between OFF and ON: stays
        seconds(0.5);
        assertEquals(TiltState.TILTED, tw.out().state);
        t.pitchRad = Math.toRadians(1.0); // under OFF: LEVEL only after 0.2 s
        seconds(0.1);
        assertEquals(TiltState.TILTED, tw.out().state);
        seconds(0.2);
        assertEquals(TiltState.LEVEL, tw.out().state);
    }

    @Test
    public void aRoutineSampleOverTheOnLimitStartsABurst() {
        t.rollRad = Math.toRadians(3.0); // on a ball, no bump seen
        seconds(0.6);
        assertTrue(tw.burstWanted());
        assertEquals(TiltState.TILTED, tw.out().state);
        seconds(3.0);
        assertTrue("extended while not level", tw.burstWanted());
        t.rollRad = 0.0;
        seconds(1.0);
        assertFalse(tw.burstWanted());
        assertEquals(TiltState.LEVEL, tw.out().state);
    }

    @Test
    public void aSilentImuInABurstIsUnknownNeverLevel() {
        seconds(1.0);
        slotFollowsBurst = false;
        t.imuEvery = 1000000; // the IMU stops answering
        loop(true);
        seconds(0.4);
        assertNotEquals(TiltState.TILT_UNKNOWN, tw.out().state);
        seconds(0.2);
        assertEquals(TiltState.TILT_UNKNOWN, tw.out().state);
        assertEquals("fails closed", 1.0, tw.factor(), 0.0);
        seconds(3.0);
        assertEquals("never LEVEL from silence", TiltState.TILT_UNKNOWN, tw.out().state);
        assertTrue(tw.burstWanted());
        slotFollowsBurst = true; // the IMU is back and level
        seconds(0.1);
        assertNotEquals("the level hold first", TiltState.LEVEL, tw.out().state);
        seconds(0.3);
        assertEquals(TiltState.LEVEL, tw.out().state);
    }

    @Test
    public void noImuInABurstIsUnknown() {
        t.imuConnected = false;
        loop(true);
        assertEquals(TiltState.TILT_UNKNOWN, tw.out().state);
        assertEquals(TiltState.TILT_UNKNOWN, t.sig.tiltState);
    }

    @Test
    public void theTiltFactorGrowsWithTiltAndStepAndIsZeroWhenStill() {
        assertEquals(0.0, tw.factor(), 0.0);
        assertEquals(0.0, tw.positionVarianceM2(0.05), 0.0);
        loop(true);
        t.pitchRad = Math.toRadians(2.5);
        seconds(0.1);
        double f1 = tw.factor();
        assertEquals(2.5 / 4.0, f1, 1e-6);
        assertEquals(f1, t.sig.tiltFactor, 0.0);
        t.pitchRad = Math.toRadians(3.5);
        seconds(0.1);
        double f2 = tw.factor();
        assertTrue(f2 > f1);
        t.pitchRad = Math.toRadians(6.0);
        seconds(0.1);
        assertEquals("capped at 1", 1.0, tw.factor(), 0.0);
        assertEquals("zero when still (no step)", 0.0, tw.positionVarianceM2(0.0), 0.0);
        assertTrue("grows with the step", tw.positionVarianceM2(0.02) > tw.positionVarianceM2(0.01));
        assertEquals(0.01 * 0.01, tw.positionVarianceM2(0.01), 1e-12);
    }

    @Test
    public void theTiltIsTheCombinedAngleFromTheLevelReference() {
        tw.setLevelReference(Math.toRadians(1.0), Math.toRadians(-0.5));
        t.pitchRad = Math.toRadians(1.0);
        t.rollRad = Math.toRadians(-0.5);
        loop(true);
        loop(false); // the first burst sample
        assertEquals(0.0, tw.out().tiltRad, 1e-9);
        t.pitchRad = Math.toRadians(1.0 + 3.0);
        t.rollRad = Math.toRadians(-0.5 + 4.0);
        loop(false);
        double expected = StrictMath.acos(StrictMath.cos(Math.toRadians(3.0)) * StrictMath.cos(Math.toRadians(4.0)));
        assertEquals(expected, tw.out().tiltRad, 1e-12);
        assertTrue(tw.out().tiltRateRadPerS > 0.0);
    }

    @Test
    public void burstRequestsFromOtherOwnersExtendIt() {
        loop(true);
        requests = 1; // a collect leg asks
        seconds(2.0);
        assertTrue(tw.burstWanted());
        requests = 0;
        seconds(0.52);
        assertFalse(tw.burstWanted());
    }
}
