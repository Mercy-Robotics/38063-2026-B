package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.4 and 18.1, TEST-PLAN.md 4.7 ({@code StartAssertTest}, M3-PLAN.md 1.1; AUTO-SPIN.md 6.1, causes
 * C1, C2, C4; M1 R9): read first, re-send until a clean READY reading is within 3 in and 5 deg, never on the path-start
 * loop, 0.5 s then START_POSE_NOT_SEEN and the hold, and a reset seen through resetCount re-takes the offset.
 */
public class StartAssertTest {
    private SpinFixtures.Trace t;
    private OdometryGuard odom;
    private StartAssert sa;
    private final PoseSeed seed = new PoseSeed();
    private boolean zeroing;
    private int resends;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        t.xM = 0.4;
        t.yM = -1.2;
        t.headingRad = Math.PI / 2;
        odom = new OdometryGuard(SpinFixtures.view());
        sa = new StartAssert(SpinFixtures.view());
    }

    private boolean loop() {
        t.step();
        return decide();
    }

    private boolean decide() {
        odom.accept(t.odo, t.ctx, t.sig);
        boolean asserted = sa.process(t.odo, zeroing, seed, t.ctx, t.sig);
        if (sa.out().resend) {
            resends++;
        }
        return asserted;
    }

    /** INIT: a few loops, the confirm seed, a few more loops. */
    private void init() {
        for (int i = 0; i < 5; i++) {
            loop();
        }
        seed.set(PoseSeed.Kind.INIT_CONFIRM, 1.0, 2.0, 0.5, 0.003, 0.025, Math.toRadians(1.5), 0.0, t.ctx.nowNs);
        for (int i = 0; i < 20; i++) {
            loop();
        }
        assertTrue(sa.out().seedOdoValid);
        assertEquals(LocSignals.StartState.IDLE, t.sig.startState);
    }

    /** The START loop: the step (inputs read), then START, then the decision on this loop's inputs. */
    private boolean startLoop() {
        t.step();
        sa.start(seed, t.ctx);
        return decide();
    }

    @Test
    public void aCleanReadingAtStartAssertsAndThePathWaitsOneLoop() {
        init();
        assertTrue(startLoop());
        assertTrue(sa.out().assertedEvent);
        assertTrue(t.sig.raised(LocSignals.EVT_START_ASSERTED));
        assertEquals(LocSignals.StartState.ASSERTED, t.sig.startState);
        assertFalse("never on the same loop as a path start", sa.out().pathAllowed);
        assertEquals(PoseSeed.Kind.START, sa.out().request.kind);
        assertEquals(1.0, sa.out().request.xM, 0.0);
        assertEquals(t.odo.xMm * 0.001, sa.out().odoXM, 1e-12);
        loop();
        assertTrue(sa.out().pathAllowed);
        assertFalse(sa.out().assertedEvent);
        assertFalse(t.sig.hold);
    }

    @Test
    public void theStartLoopDecidesOnItsOwnInputsNotOnInit() {
        init();
        t.move(0.09, 0.0); // pushed 9 cm between the last INIT loop and START: the INIT reading was clean, this one is not
        assertFalse(startLoop());
        assertTrue("re-sent, not asserted from the stale INIT reading", sa.out().resend);
    }

    @Test
    public void startDuringCalibratingWaits() {
        init();
        zeroing = true;
        t.odo.status = OdometryInputs.Status.CALIBRATING;
        assertFalse(startLoop());
        for (int i = 0; i < 10; i++) {
            t.step();
            t.odo.status = OdometryInputs.Status.CALIBRATING;
            assertFalse(decide());
            assertTrue(sa.out().resend);
        }
        zeroing = false;
        t.odo.status = OdometryInputs.Status.READY;
        assertTrue(loop());
        assertFalse(t.sig.hold);
    }

    @Test
    public void aReadingOverThreeInchesIsResentThenNotSeen() {
        init();
        t.move(0.08, 0.0); // 3.1 in
        loop();
        loop();
        resends = 0;
        assertFalse(startLoop());
        assertTrue(sa.out().resend);
        while (sa.out().state == LocSignals.StartState.WAITING) {
            loop();
        }
        assertEquals(LocSignals.StartState.NOT_SEEN, sa.out().state);
        assertTrue(resends >= 20);
        assertTrue(t.sig.hold);
        assertEquals(RejectReason.START_POSE_NOT_SEEN, t.sig.holdReason);
        assertTrue(sa.out().elapsedS >= 0.5 - 1e-9 && sa.out().elapsedS < 0.55);
    }

    @Test
    public void aReadingOverFiveDegreesIsResent() {
        init();
        t.headingRad += Math.toRadians(6.0);
        loop();
        assertFalse(startLoop());
        assertTrue(sa.out().resend);
    }

    @Test
    public void aReadingJustInsideTheToleranceAsserts() {
        init();
        t.move(0.07, 0.0); // 2.76 in
        t.headingRad += Math.toRadians(4.5);
        loop();
        assertTrue(startLoop());
    }

    @Test
    public void noCleanReadingInHalfASecondIsStartPoseNotSeenAndTheHold() {
        init();
        t.step();
        t.odo.status = OdometryInputs.Status.NOT_READY;
        sa.start(seed, t.ctx);
        decide();
        boolean holdEvent = false;
        for (int i = 0; i < 40; i++) {
            t.step();
            t.odo.status = OdometryInputs.Status.NOT_READY;
            decide();
            holdEvent |= t.sig.raised(LocSignals.EVT_START_POSE_NOT_SEEN) && t.sig.raised(LocSignals.EVT_AUTO_HOLD);
        }
        assertTrue(holdEvent);
        assertTrue(sa.out().hold);
        assertTrue(t.sig.hold);
        assertFalse(sa.out().pathAllowed);
        t.odo.status = OdometryInputs.Status.READY;
        loop();
        assertEquals("given up: stays NOT_SEEN", LocSignals.StartState.NOT_SEEN, sa.out().state);
    }

    @Test
    public void aResetSeenThroughResetCountRetakesTheOffset() {
        init();
        zeroing = true; // START came while the gyro zero (resetPosAndIMU) was out
        assertFalse(startLoop());
        // it lands: the device pose is now (0, 0, 0), and the IO counted the write
        zeroing = false;
        t.originXM = t.xM;
        t.originYM = t.yM;
        t.originHeadingRad = t.headingRad;
        t.odo.resetCount++;
        int n = 0;
        while (!sa.out().assertedEvent && n++ < 10) {
            loop();
        }
        assertTrue(sa.out().assertedEvent);
        assertTrue("the offset is re-taken (M1 R9)", sa.out().retaken);
        assertEquals(0.0, sa.out().odoXM, 1e-12);
        assertTrue(n <= 3);
        assertFalse(t.sig.hold);
    }

    @Test
    public void aReZeroInInitRetakesTheSeededOdometryPose() {
        init();
        // a still re-zero in INIT: the device frame moved, the robot did not
        t.originXM = t.xM;
        t.originYM = t.yM;
        t.originHeadingRad = t.headingRad;
        for (int i = 0; i < 5; i++) {
            loop();
        }
        assertEquals(0.0, sa.out().seedOdoXM, 1e-12);
        assertTrue(startLoop());
        assertFalse(sa.out().retaken);
    }
}
