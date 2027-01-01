package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.math.Angles;
import org.junit.Before;
import org.junit.Test;

/**
 * The Pinpoint and hub IMU heading cross-check. The window check needs two checks in a row and the seed check three; a
 * TeleOp trip is IMU mode for good, and an AUTO trip is {@code HEADING_DISAGREE} with the hold on the same loop.
 */
public class HeadingCheckTest {
    private SpinFixtures.Trace t;
    private OdometryGuard odom;
    private HeadingCheck hc;
    private boolean running;
    private boolean auto;
    private int checks;
    private int trips;
    /** Pass the reset flag as LocalizationStep does after START. */
    private boolean rebaseOnReset;
    private int resets;

    @Before
    public void setUp() {
        t = new SpinFixtures.Trace();
        t.device = false;
        t.headingRad = 0.7;
        odom = new OdometryGuard();
        hc = new HeadingCheck();
        running = true;
    }

    private void teleOp() {
        auto = false;
        t.imuEvery = 25; // the paced IMU slot, about 2 Hz
    }

    private void autoMode() {
        auto = true;
        t.imuEvery = 5; // fastHeading in AUTO, about 10 Hz
    }

    private void loop() {
        t.step();
        odom.accept(t.odo, t.ctx, t.sig);
        boolean rebase = rebaseOnReset && (t.sig.resetSeen || odom.out().resetExpected);
        hc.process(t.sig.odomHeadingRad, t.sig.odomAccepted, rebase, 0.0, t.imu, running, auto, t.ctx, t.sig);
        if (hc.out().checked) {
            checks++;
        }
        if (hc.out().tripEvent) {
            trips++;
        }
        if (t.sig.resetSeen) {
            resets++;
        }
    }

    private void seconds(double s) {
        int n = (int) Math.round(s / t.loopS);
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    @Test
    public void theWindowLimitIsFiveDegreesPlusThreePercentOfTheImuTurn() {
        teleOp();
        seconds(3.0);
        assertEquals(Math.toRadians(5.0), hc.out().windowLimitRad, 1e-9);
        t.turnRadPerS = Math.toRadians(20.0);
        seconds(4.0);
        double turnedDeg = (Math.toDegrees(hc.out().windowLimitRad) - 5.0) / 0.03;
        assertTrue("turned in the window: " + turnedDeg, turnedDeg > 35.0 && turnedDeg < 60.0);
    }

    @Test
    public void noSwitchOnNoise() {
        teleOp();
        Random r = new Random(38063);
        seconds(1.0);
        for (int i = 0; i < 150 * 50; i++) {
            t.turnRadPerS = Math.toRadians(120.0 * Math.sin(i * 0.01)); // driving, turning both ways
            t.pinpointErrRad = Math.toRadians(1.0) * (r.nextDouble() * 2.0 - 1.0); // +-1 deg read noise
            loop();
        }
        assertTrue("checks ran", checks > 200);
        assertEquals(0, trips);
        assertFalse(hc.out().imuMode);
        assertEquals(PoseState.HeadingSource.PINPOINT, t.sig.headingMode);
    }

    @Test
    public void oneCheckOverTheLimitIsNotATrip() {
        teleOp();
        seconds(3.0);
        // one 8 deg read error that lasts for just one check, then gone (FieldLab's rule would trip here)
        int at = checks;
        t.pinpointErrRad = Math.toRadians(8.0);
        while (checks == at) {
            loop();
        }
        assertEquals(1, hc.out().windowOver);
        t.pinpointErrRad = 0.0;
        seconds(5.0);
        assertEquals(0, trips);
    }

    @Test
    public void aPodHeadingFaultSwitchesWithinTwoChecksInTeleOp() {
        teleOp();
        seconds(3.0);
        double offsetBefore = t.sig.imuOffsetRad;
        int at = checks;
        t.pinpointErrRad = Math.toRadians(8.0); // a pod-heading fault: the Pinpoint heading steps and stays
        while (trips == 0 && checks < at + 5) {
            loop();
        }
        assertEquals(1, trips);
        assertTrue("within 2 checks", checks - at <= 2);
        assertFalse(hc.out().tripBySeed);
        assertTrue(hc.out().imuMode);
        assertEquals(PoseState.HeadingSource.IMU, t.sig.headingMode);
        assertTrue(t.sig.raised(LocSignals.EVT_HEADING_SOURCE_IMU));
        assertTrue(t.sig.raised(LocSignals.EVT_HEADING_DISAGREE));
        assertFalse("TeleOp never holds", t.sig.hold);
        assertEquals("c_imu from the last agreeing check", offsetBefore, t.sig.imuOffsetRad, 1e-6);
        // in IMU mode every fresh healthy sample is a heading measurement: z = yaw + c_imu is the true heading
        boolean fresh = false;
        for (int i = 0; i < 30; i++) {
            loop();
            if (t.sig.imuHeadingFresh) {
                fresh = true;
                double z = t.sig.imuYawRad + t.sig.imuOffsetRad;
                assertEquals(0.0, Angles.error(t.headingRad, z), Math.toRadians(0.01));
            }
        }
        assertTrue(fresh);
        assertTrue("IMU mode reads fast", t.sig.fastHeadingWanted);
    }

    /** A slow Pinpoint drift agrees with the IMU for seconds: the offset must not learn it. */
    @Test
    public void theImuOffsetDoesNotFollowADriftingPinpoint() {
        teleOp();
        hc.setSeed();
        seconds(3.0);
        double truth = t.sig.imuOffsetRad;
        t.pinpointBiasRadPerS = Math.toRadians(2.0);
        for (int i = 0; i < 1000 && trips == 0; i++) {
            loop();
        }
        assertEquals(1, trips);
        assertEquals("the heading we switch to", 0.0, Angles.error(truth, t.sig.imuOffsetRad), Math.toRadians(1.0));
    }

    @Test
    public void noSwitchBack() {
        teleOp();
        seconds(3.0);
        t.pinpointErrRad = Math.toRadians(8.0);
        seconds(3.0);
        assertTrue(hc.out().imuMode);
        t.pinpointErrRad = 0.0; // the sources agree again
        seconds(30.0);
        assertTrue("no switching back, so it cannot flap", hc.out().imuMode);
        assertEquals(1, trips);
    }

    @Test
    public void inAutoATripIsHeadingDisagreeAndTheHoldOnTheSameLoop() {
        autoMode();
        seconds(3.0);
        t.pinpointErrRad = Math.toRadians(8.0);
        while (trips == 0 && t.ctx.tS < 10.0) {
            loop();
        }
        assertEquals(1, trips);
        assertTrue(hc.out().autoTripped);
        assertFalse("AUTO never follows the IMU", hc.out().imuMode);
        assertEquals(PoseState.HeadingSource.PINPOINT, t.sig.headingMode);
        assertTrue(t.sig.hold);
        assertEquals(RejectReason.HEADING_DISAGREE, t.sig.holdReason);
        assertEquals(RejectReason.HEADING_DISAGREE, t.sig.tripReason);
        assertTrue(t.sig.raised(LocSignals.EVT_HEADING_DISAGREE));
        assertTrue("the hold starts on the trip loop", t.sig.raised(LocSignals.EVT_AUTO_HOLD));
        seconds(5.0);
        assertEquals("latched: one trip", 1, trips);
        assertTrue(t.sig.hold);
    }

    @Test
    public void theSeedCheckTripsOnASteadyTwoDegreePerSecondDriftWithinSixSeconds() {
        autoMode();
        hc.setSeed();
        seconds(0.2);
        double start = t.ctx.tS;
        t.pinpointBiasRadPerS = Math.toRadians(2.0); // a bad gyro zero: 4 deg per 2 s window, under 5 deg forever
        while (trips == 0 && t.ctx.tS - start < 10.0) {
            loop();
            assertTrue("the window check never sees it", hc.out().windowOver < 2);
        }
        assertEquals(1, trips);
        assertTrue(hc.out().tripBySeed);
        assertTrue("tripped after " + (t.ctx.tS - start) + " s", t.ctx.tS - start < 6.0);
        assertTrue(t.sig.hold);
    }

    @Test
    public void theSeedCheckNeedsThreeChecksInARow() {
        autoMode();
        hc.setSeed();
        seconds(0.5);
        t.pinpointBiasRadPerS = Math.toRadians(2.0);
        while (hc.out().seedOver == 0 && t.ctx.tS < 20.0) {
            loop();
        }
        assertEquals("the first check over the seed limit", 1, hc.out().seedOver);
        assertEquals(0, trips);
        int first = checks;
        while (trips == 0 && checks < first + 10) {
            loop();
        }
        assertEquals(1, trips);
        assertTrue(hc.out().tripBySeed);
        assertEquals(3, hc.out().seedOver);
        assertEquals("the third check in a row trips", 2, checks - first);
    }

    @Test
    public void neverOnASlowImuDriftOverAWholeMatch() {
        teleOp();
        hc.setSeed();
        t.imuDriftRadPerS = Math.toRadians(0.5) / 60.0; // 0.5 deg/min
        for (int i = 0; i < 150 * 50; i++) {
            t.turnRadPerS = Math.toRadians(60.0 * Math.sin(i * 0.004));
            loop();
        }
        assertEquals(0, trips);
        assertTrue(hc.out().seedDiffRad < Math.toRadians(2.0));
    }

    @Test
    public void fastHeadingWhileAutoRuns() {
        autoMode();
        running = false;
        seconds(0.5);
        assertFalse("not in INIT", t.sig.fastHeadingWanted);
        running = true;
        seconds(0.5);
        assertTrue(t.sig.fastHeadingWanted);
        teleOp();
        seconds(0.5);
        assertFalse("TeleOp in Pinpoint mode reads the paced slot", t.sig.fastHeadingWanted);
    }

    @Test
    public void noCheckBeforeStart() {
        autoMode();
        running = false;
        t.pinpointErrRad = Math.toRadians(30.0);
        seconds(5.0);
        assertEquals(0, checks);
        assertEquals(0, trips);
    }

    @Test
    public void theSeedReportsTheChangesSinceIt() {
        autoMode();
        hc.setSeed();
        seconds(0.5);
        t.turnRadPerS = Math.toRadians(45.0);
        seconds(2.0);
        assertTrue(hc.out().seedValid);
        assertEquals(Math.toRadians(90.0), hc.out().pinpointSinceSeedRad, Math.toRadians(5.0));
        assertEquals(hc.out().pinpointSinceSeedRad, hc.out().imuSinceSeedRad, Math.toRadians(5.0));
    }

    /**
     * A Pinpoint restart or reset button mid-OpMode: the pose falls to (0, 0, 0) while the robot is still, a heading
     * step of 0.7 rad (40 deg) that OdometryGuard confirms as a reset.
     */
    private void resetStepWhileStill() {
        seconds(3.0);
        t.originXM = t.xM;
        t.originYM = t.yM;
        t.originHeadingRad = t.headingRad; // the Pinpoint's heading jumps to 0; the robot does not turn
        seconds(4.0);
        assertEquals("OdometryGuard confirmed the reset", 1, resets);
    }

    @Test
    public void aConfirmedResetIsNotATurnInAuto() {
        autoMode();
        rebaseOnReset = true;
        resetStepWhileStill();
        assertTrue("checks ran", checks > 20);
        assertEquals("a reset step is not a disagreement", 0, trips);
        assertFalse(hc.out().autoTripped);
        assertFalse(t.sig.hold);
        assertTrue("the seed was re-taken and agrees again", hc.confirmsHeading());
    }

    @Test
    public void aConfirmedResetIsNotATurnInTeleOp() {
        teleOp();
        rebaseOnReset = true;
        resetStepWhileStill();
        assertEquals(0, trips);
        assertFalse("no IMU mode after a reset", hc.out().imuMode);
    }

    @Test
    public void withoutTheResetFlagTheStepTrips() {
        autoMode();
        resetStepWhileStill();
        assertTrue("the control: counted as a turn, the step trips", hc.out().autoTripped);
    }
}
