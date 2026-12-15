package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.4, 6.6.7, and 18.1, TEST-PLAN.md 4.7 ({@code ImuCrossCheckTest}, M3-PLAN.md 1.1): the hub IMU health
 * rules. A frozen, identity, exactly-0, or jumping IMU ({@code IMU_FROZEN}, {@code IMU_IDENTITY}, {@code IMU_ZERO},
 * {@code IMU_JUMP}) turns the cross-check off, never trips it, and is never followed; it is re-initialized at most once
 * every 2 s, and believed again after 10 healthy samples with a new seed.
 */
public class ImuCrossCheckTest {
    private SpinFixtures.Trace t;
    private OdometryGuard odom;
    private HeadingCheck hc;
    private boolean auto = true;
    private int trips;
    private int reinits;
    private int refusals;
    private RejectReason lastRefusal = RejectReason.NONE;
    private boolean followedUnhealthy;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        t.imuEvery = 5;
        t.headingRad = -0.4;
        odom = new OdometryGuard(SpinFixtures.view());
        hc = new HeadingCheck(SpinFixtures.view());
    }

    private void loop() {
        t.step();
        odom.accept(t.odo, t.ctx, t.sig);
        process();
    }

    /** The check on this loop's inputs (a test may change the IMU inputs between the step and this). */
    private void process() {
        hc.process(t.sig.odomHeadingRad, t.sig.odomAccepted, 0.0, t.imu, true, auto, t.ctx, t.sig);
        if (hc.out().tripEvent) {
            trips++;
        }
        if (hc.out().wantReinit) {
            reinits++;
        }
        if (hc.out().imuReason != RejectReason.NONE) {
            refusals++;
            lastRefusal = hc.out().imuReason;
            assertTrue(t.sig.raised(LocSignals.EVT_IMU_REFUSED));
        }
        if (t.sig.imuHeadingFresh && (!hc.imuHealthy() || t.imuFrozen)) {
            followedUnhealthy = true;
        }
    }

    private void seconds(double s) {
        int n = (int) Math.round(s / t.loopS);
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    @Test
    public void aHealthyImuIsBelieved() {
        seconds(2.0);
        assertTrue(hc.imuHealthy());
        assertTrue(t.sig.imuHealthy);
        assertEquals(0, refusals);
    }

    @Test
    public void aFrozenImuIsRefusedAndNeverTrips() {
        seconds(3.0);
        t.imuFrozen = true;
        t.turnRadPerS = Math.toRadians(30.0); // the Pinpoint turns, the frozen yaw does not
        seconds(3.0);
        assertEquals(RejectReason.IMU_FROZEN, lastRefusal);
        assertFalse(hc.imuHealthy());
        assertFalse(t.sig.imuHealthy);
        assertEquals("a frozen IMU never trips the check", 0, trips);
        assertFalse(t.sig.hold);
    }

    @Test
    public void aStillRobotWithAQuietImuIsNotFrozen() {
        seconds(2.0);
        t.imuFrozen = true; // bit-identical yaws, but the Pinpoint does not turn either
        seconds(5.0);
        assertEquals(0, refusals);
        assertTrue(hc.imuHealthy());
    }

    @Test
    public void anIdentityQuaternionIsRefused() {
        seconds(2.0);
        t.imu.quatW = 1.0;
        t.imu.quatX = 0.0;
        t.imu.quatY = 0.0;
        t.imu.quatZ = 0.0;
        t.pinpointErrRad = Math.toRadians(8.0); // a real pod fault while the IMU is unhealthy
        seconds(3.0);
        assertEquals(RejectReason.IMU_IDENTITY, lastRefusal);
        assertFalse(hc.imuHealthy());
        assertEquals("an unhealthy IMU never trips the check", 0, trips);
    }

    @Test
    public void aYawOfExactlyZeroAfterBeingElsewhereIsRefused() {
        seconds(2.0);
        // the IMU reset after a shock: its yaw reads exactly 0 and moves on from there
        t.imuOffsetRad = -t.headingRad;
        boolean zeroSeen = false;
        while (!zeroSeen) {
            t.step();
            odom.accept(t.odo, t.ctx, t.sig);
            if (t.imu.fresh) {
                t.imu.yawRad = 0.0;
                zeroSeen = true;
            }
            process();
        }
        assertEquals(RejectReason.IMU_ZERO, lastRefusal);
        assertFalse(hc.imuHealthy());
        seconds(0.5);
        assertFalse("not believed before 10 healthy samples", hc.imuHealthy());
        seconds(1.5);
        assertTrue("believed again after 10 healthy samples", hc.imuHealthy());
        t.turnRadPerS = Math.toRadians(20.0);
        seconds(4.0);
        assertEquals("the new seed and history: the old offset never trips", 0, trips);
    }

    @Test
    public void aJumpOverTheTopTurnRateIsRefused() {
        seconds(2.0);
        t.imuOffsetRad += Math.toRadians(90.0); // 90 deg in 0.1 s: over 540 deg/s
        seconds(0.2);
        assertEquals(RejectReason.IMU_JUMP, lastRefusal);
        assertFalse(hc.imuHealthy());
        seconds(4.0);
        assertTrue(hc.imuHealthy());
        assertEquals(0, trips);
    }

    @Test
    public void anUnhealthyImuIsReinitializedAtMostEveryTwoSeconds() {
        seconds(2.0);
        t.imu.quatW = 1.0;
        t.imu.quatZ = 0.0;
        seconds(10.0);
        assertTrue("re-initialized " + reinits, reinits >= 4 && reinits <= 6);
    }

    @Test
    public void aMissingImuIsNeverReinitializedOrChecked() {
        t.imuConnected = false;
        seconds(10.0);
        assertEquals(0, reinits);
        assertFalse(hc.imuHealthy());
        assertEquals(0, trips);
    }

    @Test
    public void anUnhealthyImuIsNeverFollowedInImuMode() {
        auto = false;
        t.imuEvery = 25;
        seconds(3.0);
        t.pinpointErrRad = Math.toRadians(8.0);
        seconds(3.0);
        assertTrue(hc.imuMode());
        t.imuFrozen = true;
        t.turnRadPerS = Math.toRadians(30.0);
        seconds(10.0);
        assertFalse(hc.imuHealthy());
        assertFalse("a frozen IMU is never followed, also before the freeze is named", followedUnhealthy);
        assertTrue("IMU mode stays", hc.imuMode());
    }
}
