package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

/**
 * The guarded gyro zero: none before the INIT confirm, only after 1 s still (pods and IMU), the drift check, the re-zeros
 * and REFUSED, the pods-only mode, and nothing after START but the restart recovery.
 */
public class GyroGuardTest {
    private SpinFixtures.Trace t;
    private OdometryGuard odom;
    private GyroGuard g;
    private boolean imuHealthy;
    private boolean commandedStill;
    private int zeroStarts;
    private long firstZeroLoop;

    @Before
    public void setUp() {
        build();
    }

    private void build() {
        t = new SpinFixtures.Trace();
        t.imuEvery = 5;
        t.xM = 0.4;
        t.yM = -1.2;
        t.headingRad = 1.0;
        odom = new OdometryGuard();
        g = new GyroGuard();
        imuHealthy = true;
        commandedStill = true;
        zeroStarts = 0;
        firstZeroLoop = -1;
    }

    private void loop() {
        t.step();
        odom.accept(t.odo, t.ctx, t.sig);
        g.process(t.odo, t.imu, imuHealthy && t.imuConnected, commandedStill, t.ctx, t.req, t.sig);
        if (g.out().zeroStartEvent) {
            zeroStarts++;
            if (firstZeroLoop < 0) {
                firstZeroLoop = t.ctx.loopIndex;
            }
        }
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    private void seconds(double s) {
        loops((int) Math.round(s / t.loopS));
    }

    /** Confirm, and run until the first drift check passed. */
    private void zeroedOk() {
        loops(5);
        g.initConfirm();
        seconds(4.0);
        assertEquals(GyroState.OK, g.state());
        assertEquals(1, t.resets);
    }

    private String line() {
        StringBuilder sb = new StringBuilder();
        g.statusLine(sb);
        return sb.toString();
    }

    @Test
    public void noZeroBeforeTheInitConfirm() {
        seconds(10.0);
        assertEquals(0, t.resets);
        assertEquals(0, t.recalibrations);
        assertEquals(0, zeroStarts);
        assertEquals("Gyro: waiting for INIT confirm (hands off, hold RS 1 s)", line());
    }

    @Test
    public void theFirstZeroIsAResetOnlyAfterOneSecondStill() {
        loops(5);
        long confirmLoop = t.ctx.loopIndex;
        g.initConfirm();
        seconds(0.9);
        assertEquals("not before 1 s still", 0, zeroStarts);
        seconds(0.3);
        assertEquals(1, zeroStarts);
        double afterS = (firstZeroLoop - confirmLoop) * t.loopS;
        assertTrue("after " + afterS + " s", afterS >= 1.0 && afterS < 1.1);
        seconds(1.0);
        assertEquals("the first zero is resetPosAndIMU", 1, t.resets);
        assertEquals(0, t.recalibrations);
        assertTrue(t.sig.gyroState == GyroState.ZEROING || t.sig.gyroState == GyroState.OK);
        seconds(1.5);
        assertEquals(GyroState.OK, g.state());
        assertEquals(GyroState.OK, t.sig.gyroState);
        assertTrue(g.state().allowsAuto());
    }

    /** Only the zero the guard asked for keeps the pose's certainty: another reset of the Pinpoint does not. */
    @Test
    public void onlyItsOwnInitZeroIsMarkedAsOwn() {
        loops(5);
        g.initConfirm();
        boolean own = false;
        for (int k = 0; k < 200; k++) {
            loop();
            assertTrue("loop " + k, !t.sig.resetSeen || t.sig.ownInitZero);
            own |= t.sig.resetSeen;
        }
        assertTrue("the zero was seen", own);
        g.pinpointRestarted();
        loop();
        assertFalse(t.sig.ownInitZero);
        seconds(3.0);
        assertFalse(t.sig.ownInitZero);
    }

    /** START and sticks right after the zero was asked for: the gyro calibrates on the move. */
    @Test
    public void drivingOffBeforeTheZeroLandsIsSuspectUntilAStillZero() {
        loops(5);
        g.initConfirm();
        while (zeroStarts == 0) {
            loop();
        }
        loops(5);
        g.start();
        loop();
        assertFalse("START alone is no reason", t.sig.headingSuspect);
        commandedStill = false;
        for (int k = 0; k < 100; k++) {
            t.move(0.01, 0.0);
            loop();
            assertTrue("loop " + k, t.sig.headingSuspect);
            assertFalse("loop " + k + ": trusted as a still zero", t.sig.resetSeen && t.sig.ownInitZero);
        }
        commandedStill = true;
        while (zeroStarts == 1) {
            loop();
        }
        commandedStill = false;
        seconds(1.0);
        assertTrue("the recovery zero was driven off too", t.sig.headingSuspect);
        commandedStill = true;
        seconds(3.0);
        assertFalse(t.sig.headingSuspect);
    }

    @Test
    public void drivingOffAfterTheZeroLandedKeepsTheHeading() {
        loops(5);
        g.initConfirm();
        while (zeroStarts == 0) {
            loop();
        }
        g.start();
        while (g.zeroInProgress()) {
            loop();
        }
        commandedStill = false;
        for (int k = 0; k < 100; k++) {
            t.move(0.01, 0.0);
            loop();
            assertFalse(t.sig.headingSuspect);
        }
        assertEquals(GyroState.OK, g.state());
    }

    @Test
    public void podsOverEightTicksInASecondAreNotStill() {
        g.initConfirm();
        for (int i = 0; i < 300; i++) {
            if (i % 5 == 0) {
                t.xTicks += 1; // 10 ticks a second: a hand resting on the robot
            }
            loop();
        }
        assertEquals(0, zeroStarts);
        assertEquals(GyroState.WAITING_STILL, g.state());
        assertTrue(line(), line().startsWith("Gyro: waiting for still (pods "));
    }

    @Test
    public void podsUnderEightTicksInASecondAreStill() {
        g.initConfirm();
        for (int i = 0; i < 100; i++) {
            if (i % 10 == 0) {
                t.xTicks += 1; // 5 ticks a second: vibration
            }
            loop();
        }
        assertEquals(1, zeroStarts);
    }

    @Test
    public void carriedPodsStillButImuTurningIsNotStill() {
        g.initConfirm();
        t.turnRadPerS = Math.toRadians(3.0); // carried on a turntable: the pods do not move, the IMU turns
        seconds(5.0);
        assertEquals(0, zeroStarts);
        assertTrue(line(), line().contains("IMU 3.0 deg/s"));
    }

    @Test
    public void aRobotTurnedAcrossTheConfirmIsNeverZeroedWhileTurning() {
        double[] rates = {5.0, 20.0, 90.0, 180.0};
        for (double r : rates) {
            build();
            t.turnRadPerS = Math.toRadians(r);
            loops(10);
            g.initConfirm();
            for (int i = 0; i < 200; i++) {
                t.xTicks += 20; // a turning mecanum moves its pods
                t.yTicks -= 20;
                loop();
            }
            assertEquals(r + " deg/s: never zeroed while turning", 0, zeroStarts);
            t.turnRadPerS = 0.0;
            seconds(4.0);
            assertEquals(1, t.resets);
            assertEquals(r + " deg/s: the zero was taken still", 0.0, t.pinpointBiasRadPerS, 0.0);
            assertEquals(GyroState.OK, g.state());
        }
    }

    @Test
    public void driftOverTheLimitReZeros() {
        zeroedOk();
        t.pinpointBiasRadPerS = Math.toRadians(0.5); // a bad zero, found by the next still window
        boolean drift = false;
        for (int i = 0; i < 110; i++) { // the next full still window
            loop();
            drift |= g.out().driftEvent;
        }
        assertTrue(drift);
        seconds(0.5);
        assertEquals("the re-zero is a recalibrate", 1, t.recalibrations);
        assertEquals(1, t.resets);
        seconds(2.0);
        assertEquals("the still re-zero cleared the bias", GyroState.OK, g.state());
    }

    @Test
    public void threeDriftingZerosGiveRefused() {
        loops(5);
        t.biasAfterZero = Math.toRadians(1.0); // every zero drifts
        g.initConfirm();
        seconds(12.0);
        assertEquals(GyroState.REFUSED, g.state());
        assertEquals(GyroState.REFUSED, t.sig.gyroState);
        assertFalse(g.state().allowsAuto());
        assertEquals("1 reset, then 2 re-zeros, then refused", 3, t.resets + t.recalibrations);
        assertEquals("Gyro: DRIFTING 1.0 deg/s, REFUSED: hands off, then hold RS 1 s", line());
        int before = t.resets + t.recalibrations;
        seconds(5.0);
        assertEquals("refused: no more zeros until a new confirm", before, t.resets + t.recalibrations);
        // a new confirm starts over (and the cause is gone)
        t.biasAfterZero = 0.0;
        g.initConfirm();
        seconds(4.0);
        assertEquals(GyroState.OK, g.state());
        assertEquals("still only one position write", 1, t.resets);
    }

    @Test
    public void theDriftingLineCountsTheZero() {
        loops(5);
        t.biasAfterZero = Math.toRadians(0.9);
        g.initConfirm();
        boolean seen = false;
        for (int i = 0; i < 600 && !seen; i++) {
            loop();
            if (g.state() == GyroState.DRIFTING) {
                seen = true;
                assertEquals("Gyro: DRIFTING 0.9 deg/s, zero 2 of 3", line());
            }
        }
        assertTrue(seen);
    }

    @Test
    public void movementThenStillnessReZerosWithRecalibrate() {
        zeroedOk();
        for (int i = 0; i < 20; i++) {
            t.move(0.004, 0.0); // pushed 8 cm
            loop();
            assertEquals("the state stays while moving", GyroState.OK, g.state());
        }
        assertTrue(g.out().movedAfterSeed);
        int refused = 0;
        for (int i = 0; i < 150; i++) {
            loop();
            if (!odom.out().accepted) {
                refused++;
            }
        }
        assertEquals("a recalibrate, never a second position write", 1, t.recalibrations);
        assertEquals(1, t.resets);
        assertEquals(GyroState.OK, g.state());
        assertEquals("only the calibrating readings are refused", 15, refused, 3);
    }

    @Test
    public void movedAfterTheSeedLatchesUntilTheNextConfirm() {
        zeroedOk();
        assertFalse(g.out().movedAfterSeed);
        t.move(0.1, 0.0);
        loop();
        assertTrue(g.out().movedAfterSeed);
        assertTrue(t.sig.raised(LocSignals.EVT_ROBOT_MOVED_AFTER_SEED));
        StringBuilder sb = new StringBuilder();
        g.movedLine(sb);
        assertTrue(sb.toString().startsWith("Robot moved after INIT confirm"));
        seconds(3.0);
        assertTrue(g.out().movedAfterSeed);
        g.initConfirm();
        seconds(4.0);
        assertFalse(g.out().movedAfterSeed);
    }

    @Test
    public void aHeadingTurnAfterTheSeedIsAMove() {
        zeroedOk();
        t.turnRadPerS = Math.toRadians(30.0);
        seconds(0.3);
        assertTrue(g.out().movedAfterSeed);
    }

    @Test
    public void noImuMeansPodsOnlyAndSaysSo() {
        t.imuConnected = false;
        imuHealthy = false;
        g.initConfirm();
        assertTrue(line().contains("waiting for still"));
        loop();
        assertTrue(line(), line().endsWith("no IMU)"));
        seconds(4.0);
        assertEquals(GyroState.NO_IMU_PODS_ONLY, g.state());
        assertTrue(g.state().allowsAuto());
        assertTrue(line(), line().startsWith("Gyro: no IMU, pods only, drift "));
        assertFalse(g.out().imuUsed);
    }

    @Test
    public void nothingIsZeroedAfterStart() {
        zeroedOk();
        g.start();
        int before = t.resets + t.recalibrations;
        for (int i = 0; i < 50; i++) {
            t.move(0.004, 0.0);
            loop();
        }
        seconds(5.0);
        t.pinpointBiasRadPerS = Math.toRadians(2.0);
        seconds(5.0);
        assertEquals(before, t.resets + t.recalibrations);
        g.initConfirm();
        seconds(3.0);
        assertEquals("a confirm after START is ignored", before, t.resets + t.recalibrations);
    }

    @Test
    public void theSuspectRecoveryIsTheOnlyZeroAfterStart() {
        zeroedOk();
        g.start();
        commandedStill = false;
        seconds(1.0);
        g.pinpointRestarted(); // a power-up zero may have been taken while the robot moved
        loop();
        assertTrue(t.sig.headingSuspect);
        assertTrue(t.sig.raised(LocSignals.EVT_HEADING_SUSPECT));
        int before = t.recalibrations;
        seconds(3.0);
        assertEquals("not while the drive is commanded", before, t.recalibrations);
        commandedStill = true;
        seconds(1.4);
        assertEquals("not before 1.5 s commanded still", before, t.recalibrations);
        seconds(1.5);
        assertEquals("one recalibrate", before + 1, t.recalibrations);
        assertEquals(1, t.resets);
        assertFalse("the landed recovery clears SUSPECT", t.sig.headingSuspect);
        seconds(5.0);
        assertEquals("only once", before + 1, t.recalibrations);
    }

    @Test
    public void aForeignResetInInitReZerosOnceStill() {
        zeroedOk();
        int before = t.recalibrations;
        g.pinpointRestarted();
        seconds(2.0);
        assertEquals(before + 1, t.recalibrations);
        assertFalse(t.sig.headingSuspect);
    }

    @Test
    public void disableGyroGuardTakesTheOldUnguardedZeroInATestBuild() {
        g.disabled = true;
        t.turnRadPerS = Math.toRadians(90.0);
        g.initConfirm();
        loop();
        assertTrue("zeroed at the confirm, turning or not", g.out().zeroStartEvent);
        assertEquals("Gyro: GUARD OFF (test build), zeroing", line());
        seconds(2.0);
        assertEquals(1, t.resets);
        assertEquals(GyroState.OK, g.state());
        assertEquals("the zero baked the turn in (the bug the guard prevents)", -Math.toRadians(90.0),
                t.pinpointBiasRadPerS, 1e-12);
    }

    @Test
    public void theStatusLineCoversEveryState() {
        assertEquals("Gyro: waiting for INIT confirm (hands off, hold RS 1 s)", line());
        g.initConfirm();
        loops(10);
        assertEquals("Gyro: waiting for still (pods 0 ticks/s, IMU 0.0 deg/s)", line());
        loops(45);
        assertEquals(GyroState.ZEROING, g.state());
        assertEquals("Gyro: zeroing", line());
        seconds(3.0);
        assertEquals(GyroState.OK, g.state());
        assertEquals("Gyro: OK, drift 0.00 deg/s", line());
        for (GyroState s : GyroState.values()) {
            assertTrue(s.name(), s.label != null && !s.label.isEmpty());
        }
    }

    @Test
    public void appendFixedRoundsWithoutAllocation() {
        StringBuilder sb = new StringBuilder();
        GyroGuard.appendFixed(sb, 0.016, 2);
        sb.append('|');
        GyroGuard.appendFixed(sb, -1.25, 1);
        sb.append('|');
        GyroGuard.appendFixed(sb, 31.4, 0);
        sb.append('|');
        GyroGuard.appendFixed(sb, Double.NaN, 1);
        assertEquals("0.02|-1.3|31|?", sb.toString());
    }
}
