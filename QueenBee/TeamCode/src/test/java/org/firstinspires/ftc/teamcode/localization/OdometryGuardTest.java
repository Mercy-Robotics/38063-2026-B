package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.3 and 18.1, TEST-PLAN.md 4.7 ({@code OdometryGuardTest}, M3-PLAN.md 1.1): every refusal alone, the
 * held pose, both fault-count rules, and the reset confirmation. Also the two checks every SPIN guard shares: the
 * fixture's tunables match {@code QbTuning.Loc} (name, type, default), and a loop of all eight guards allocates nothing.
 */
public class OdometryGuardTest {
    private SpinFixtures.Trace t;
    private OdometryGuard g;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        g = new OdometryGuard(SpinFixtures.view());
        t.xM = 0.5;
        t.yM = -0.3;
        t.headingRad = 0.2;
    }

    private boolean loop() {
        t.step();
        return g.accept(t.odo, t.ctx, t.sig);
    }

    /** Clean readings first, so a last good pose exists. */
    private void warm() {
        for (int i = 0; i < 5; i++) {
            assertTrue(loop());
        }
    }

    /** One bad reading, set up by {@code r} after the step: refused for {@code reason}, and the held pose kept. */
    private void refusesAlone(Runnable r, RejectReason reason) {
        warm();
        double x = t.sig.odomXM;
        double y = t.sig.odomYM;
        double h = t.sig.odomHeadingRad;
        t.step();
        r.run();
        assertFalse(reason.name(), g.accept(t.odo, t.ctx, t.sig));
        assertEquals(reason, g.out().reason);
        assertEquals(reason, t.sig.odomReason);
        assertFalse(t.sig.odomAccepted);
        assertTrue(t.sig.raised(LocSignals.EVT_ODOM_REFUSED));
        assertEquals("the held pose is what the Pedro view gets", x, t.sig.odomXM, 0.0);
        assertEquals(y, t.sig.odomYM, 0.0);
        assertEquals(h, t.sig.odomHeadingRad, 0.0);
        assertEquals(x, g.out().xM, 0.0);
        assertTrue("the next clean reading is accepted again", loop());
    }

    @Test
    public void notReadyIsRefused() {
        refusesAlone(() -> t.odo.status = OdometryInputs.Status.NOT_READY, RejectReason.ODOM_NOT_READY);
    }

    @Test
    public void calibratingIsRefused() {
        refusesAlone(() -> t.odo.status = OdometryInputs.Status.CALIBRATING, RejectReason.ODOM_NOT_READY);
    }

    @Test
    public void faultBadReadIsRefused() {
        refusesAlone(() -> t.odo.status = OdometryInputs.Status.FAULT_BAD_READ, RejectReason.ODOM_BAD_READ);
    }

    @Test
    public void nanInEveryFieldIsRefused() {
        refusesAlone(() -> t.odo.xMm = Double.NaN, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.yMm = Double.NaN, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.headingRad = Double.NaN, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.vxMmPerS = Double.NaN, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.vyMmPerS = Double.NaN, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.omegaRadPerS = Double.NaN, RejectReason.ODOM_NAN);
    }

    @Test
    public void infinityIsRefused() {
        refusesAlone(() -> t.odo.xMm = Double.POSITIVE_INFINITY, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.headingRad = Double.NEGATIVE_INFINITY, RejectReason.ODOM_NAN);
        refusesAlone(() -> t.odo.vyMmPerS = Double.POSITIVE_INFINITY, RejectReason.ODOM_NAN);
    }

    @Test
    public void exactZeroIsRefused() {
        refusesAlone(() -> {
            t.odo.xMm = 0.0;
            t.odo.yMm = 0.0;
            t.odo.headingRad = 0.0;
        }, RejectReason.ODOM_ZERO);
    }

    @Test
    public void aJumpOverTheTopSpeedIsRefused() {
        // 1.5 x the CAD-fed top speed x dt + 50 mm is the limit; twice that is a jump
        double limitM = 1.5 * QbConfig.Drive.FREE_SPEED_MPS * t.loopS + 0.05;
        refusesAlone(() -> t.odo.xMm += 2.0 * limitM * 1000.0, RejectReason.ODOM_JUMP);
    }

    @Test
    public void aMoveUnderTheTopSpeedIsAccepted() {
        warm();
        double limitM = 1.5 * QbConfig.Drive.FREE_SPEED_MPS * t.loopS + 0.05;
        t.move(0.8 * limitM, 0.0);
        assertTrue(loop());
    }

    @Test
    public void aTurnOverTheMaxTurnRateIsRefused() {
        double maxStepRad = Math.toRadians(540.0) * t.loopS;
        refusesAlone(() -> t.odo.headingRad += 2.0 * maxStepRad, RejectReason.ODOM_JUMP);
    }

    @Test
    public void aGyroOnlyTurnIsLoggedNotRefused() {
        warm();
        // pods still, the Pinpoint heading creeps 0.5 deg per loop: over 2 deg within 1 s
        boolean seen = false;
        for (int i = 0; i < 10; i++) {
            t.headingRad += Math.toRadians(0.5);
            assertTrue("logged only (6.6.3 table), never a refusal", loop());
            if (g.out().gyroOnlyTurn) {
                seen = true;
                assertEquals(RejectReason.ODOM_GYRO_ONLY_TURN, t.sig.odomReason);
                assertTrue(t.sig.odomAccepted);
            }
        }
        assertTrue(seen);
    }

    @Test
    public void aRealTurnMovesThePodsAndIsNoGyroOnlyTurn() {
        warm();
        for (int i = 0; i < 10; i++) {
            t.headingRad += Math.toRadians(0.5);
            t.xTicks += 30;
            t.yTicks -= 30;
            assertTrue(loop());
            assertFalse(g.out().gyroOnlyTurn);
        }
    }

    @Test
    public void fiveInARowTripUnreliable() {
        warm();
        for (int i = 0; i < 4; i++) {
            t.step();
            t.odo.status = OdometryInputs.Status.NOT_READY;
            g.accept(t.odo, t.ctx, t.sig);
            assertFalse(g.unreliable());
        }
        t.step();
        t.odo.status = OdometryInputs.Status.NOT_READY;
        g.accept(t.odo, t.ctx, t.sig);
        assertTrue(g.unreliable());
        assertTrue(t.sig.odomUnreliable);
        assertTrue(t.sig.raised(LocSignals.EVT_ODOM_UNRELIABLE));
        assertEquals(RejectReason.ODOM_UNRELIABLE, t.sig.tripReason);
    }

    @Test
    public void sixOfTwentyScatteredTripUnreliable() {
        warm();
        int[] bad = {0, 3, 6, 9, 12, 15};
        boolean tripped = false;
        for (int i = 0; i < 20; i++) {
            t.step();
            for (int b : bad) {
                if (b == i) {
                    t.odo.status = OdometryInputs.Status.FAULT_BAD_READ;
                }
            }
            g.accept(t.odo, t.ctx, t.sig);
            tripped |= g.unreliable();
            if (i < 15) {
                assertFalse("not before the sixth", g.unreliable());
            }
        }
        assertTrue(tripped);
    }

    @Test
    public void fiveOfTwentyScatteredDoNotTrip() {
        warm();
        int[] bad = {0, 4, 8, 12, 16};
        for (int i = 0; i < 40; i++) {
            t.step();
            for (int b : bad) {
                if (b == i % 20 && i < 20) {
                    t.odo.status = OdometryInputs.Status.FAULT_BAD_READ;
                }
            }
            g.accept(t.odo, t.ctx, t.sig);
            assertFalse(g.unreliable());
        }
    }

    @Test
    public void scatteredFaultsAgeOutOfTheWindow() {
        warm();
        for (int i = 0; i < 60; i++) {
            t.step();
            if (i % 5 == 0) {
                t.odo.status = OdometryInputs.Status.NOT_READY; // 4 in every 20: never 6
            }
            g.accept(t.odo, t.ctx, t.sig);
            assertFalse(g.unreliable());
        }
    }

    @Test
    public void aResetCountsOnlyAfterThreeAgreeingReadyReadings() {
        warm();
        double beforeX = t.sig.odomXM;
        // the device jumps to (0, 0, 0) and stays there (a real reset, not one bad read)
        t.originXM = t.xM;
        t.originYM = t.yM;
        t.originHeadingRad = t.headingRad;
        for (int i = 0; i < 2; i++) {
            assertFalse("confirming, still refused", loop());
            assertTrue(g.out().confirming);
            assertEquals(beforeX, t.sig.odomXM, 0.0);
            assertFalse(t.sig.resetSeen);
        }
        assertTrue("the third agreeing READY reading confirms", loop());
        assertTrue(g.out().resetConfirmed);
        assertTrue(g.out().resetNearZero);
        assertTrue(t.sig.resetSeen);
        assertTrue(t.sig.raised(LocSignals.EVT_ODOM_RESET));
        assertEquals(beforeX, g.out().beforeXM, 1e-12);
        assertEquals(0.0, t.sig.odomXM, 1e-12);
        assertTrue("then normal", loop());
        assertFalse(g.out().resetConfirmed);
    }

    @Test
    public void oneZeroReadingBetweenGoodOnesIsAGlitchNotAReset() {
        warm();
        t.step();
        t.odo.xMm = 0.0;
        t.odo.yMm = 0.0;
        t.odo.headingRad = 0.0;
        assertFalse(g.accept(t.odo, t.ctx, t.sig));
        assertTrue(loop());
        assertFalse(g.out().resetConfirmed);
        assertFalse(g.out().confirming);
    }

    @Test
    public void readingsThatDisagreeAtTheNewPoseNeverConfirm() {
        warm();
        for (int i = 0; i < 6; i++) {
            t.step();
            // each one far from the last good pose and from the one before (alternating far poses)
            t.odo.xMm = (i % 2 == 0 ? 3000.0 : -3000.0);
            assertFalse(g.accept(t.odo, t.ctx, t.sig));
            assertFalse(g.out().resetConfirmed);
        }
    }

    @Test
    public void aLandedWriteSeenThroughResetCountIsConfirmedAfterThreeCleanReadings() {
        warm();
        t.odo.resetCount++; // a recalibrate landed with no visible jump (M1 R9)
        t.step();
        t.odo.resetCount = 1;
        assertTrue(g.accept(t.odo, t.ctx, t.sig));
        assertTrue(g.out().resetExpected);
        assertFalse(g.out().resetConfirmed);
        assertTrue(loop());
        assertFalse(g.out().resetConfirmed);
        assertTrue(loop());
        assertTrue(g.out().resetConfirmed);
        assertTrue(t.sig.resetSeen);
        assertFalse(g.out().resetExpected);
    }

    @Test
    public void theFirstReadingIsTheReference() {
        t.xM = 0.0;
        t.yM = 0.0;
        t.headingRad = 0.0;
        assertTrue("a device at (0, 0, 0) from power-up is no fault", loop());
        assertTrue(loop());
    }

    @Test
    public void refusedForCountsTheTimeSinceTheLastGoodReading() {
        warm();
        for (int i = 0; i < 3; i++) {
            t.step();
            t.odo.status = OdometryInputs.Status.NOT_READY;
            g.accept(t.odo, t.ctx, t.sig);
        }
        assertEquals(3 * t.loopS, g.out().refusedForS, 1e-6);
    }

    @Test
    public void theFixtureTunablesMatchQbTuningLoc() throws Exception {
        Class<?> loc;
        try {
            loc = Class.forName("org.firstinspires.ftc.teamcode.config.QbTuning$Loc");
        } catch (ClassNotFoundException e) {
            loc = null;
        }
        assumeTrue("QbTuning.Loc lands with CORE phase A", loc != null);
        for (Field f : SpinFixtures.Tunables.Loc.class.getDeclaredFields()) {
            if (!Modifier.isStatic(f.getModifiers())) {
                continue;
            }
            Field q = loc.getField(f.getName());
            assertEquals(f.getName() + " type", f.getType(), q.getType());
            assertFalse(f.getName() + " is a tunable", Modifier.isFinal(q.getModifiers()));
            assertEquals(f.getName() + " default", String.valueOf(f.get(null)), String.valueOf(q.get(null)));
        }
    }

    @Test
    public void everySpinGuardAllocatesNothingPerLoop() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        final SpinFixtures.Trace r = new SpinFixtures.Trace();
        r.imuEvery = 5;
        final OdometryGuard odom = new OdometryGuard(SpinFixtures.view());
        final PinpointSetup setup = new PinpointSetup(SpinFixtures.view());
        final GyroGuard gyro = new GyroGuard(SpinFixtures.view());
        final TiltWatch tilt = new TiltWatch(SpinFixtures.view());
        final HeadingCheck heading = new HeadingCheck(SpinFixtures.view());
        final StartAssert start = new StartAssert(SpinFixtures.view());
        final HeadingGate gate = new HeadingGate(SpinFixtures.view());
        final SpinWatchdog watchdog = new SpinWatchdog(SpinFixtures.view());
        final DriveOutputs cmd = new DriveOutputs();
        final PoseSeed seed = new PoseSeed();
        final StringBuilder sb = new StringBuilder(256);
        final long[] k = {0};
        Runnable loop = () -> {
            r.turnRadPerS = (k[0] / 500) % 2 == 0 ? 0.0 : 0.5;
            k[0]++;
            r.step();
            odom.accept(r.odo, r.ctx, r.sig);
            setup.process(r.odo, gyro, r.ctx, r.req, r.sig);
            gyro.process(r.odo, r.imu, heading.imuHealthy(), true, r.ctx, r.req, r.sig);
            boolean bump = tilt.bump(r.odo, r.sig.odomAccepted);
            tilt.process(r.imu, bump, 0, r.ctx, r.sig);
            heading.process(r.sig.odomHeadingRad, r.sig.odomAccepted, 0.0, r.imu, true, false, r.ctx, r.sig);
            start.process(r.odo, gyro.zeroInProgress(), seed, r.ctx, r.sig);
            gate.observe(r.sig.odomAccepted);
            gate.in().gyro = r.sig.gyroState;
            gate.check(r.ctx, r.sig);
            watchdog.process(cmd, 0.1, 0.0, 0.0, r.imu, heading.imuHealthy(), true, r.ctx, r.sig);
            sb.setLength(0);
            gyro.statusLine(sb);
            setup.statusLine(r.odo, sb);
        };
        seed.set(PoseSeed.Kind.INIT_CONFIRM, 1.0, 2.0, 0.5, 0.003, 0.025, 0.02, 0.0, 0L);
        gyro.initConfirm();
        for (int i = 0; i < 3000; i++) {
            loop.run();
        }
        gyro.start();
        start.start(seed, r.ctx);
        for (int i = 0; i < 3000; i++) {
            loop.run();
        }
        long best = meter.steadyState(() -> {
            for (int i = 0; i < 5000; i++) {
                loop.run();
            }
        }, 8, null);
        assertEquals("bytes per 5000 loops of the SPIN guards", 0, best);
    }
}
