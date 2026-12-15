package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.util.Locale;

import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.5 and 18.1, TEST-PLAN.md 4.7 ({@code HeadingGateTest}, M3-PLAN.md 1.1; README A9, R-SPIN-1):
 * every fail reason alone, the hold while failing, the 2 s retry, the latch for the rest of AUTO, and never a turn.
 */
public class HeadingGateTest {
    private SpinFixtures.Trace t;
    private HeadingGate gate;
    private HeadingGate.In in;
    private boolean odomOk;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        gate = new HeadingGate(SpinFixtures.view());
        in = gate.in();
        odomOk = true;
        allGood();
    }

    /** A placed, zeroed, still robot that agrees with every witness. */
    private void allGood() {
        in.gyro = GyroState.OK;
        in.drivePowerZero = true;
        in.turnRateRadPerS = Math.toRadians(0.2);
        in.startHeadingRad = Math.PI / 2;
        in.headingRad = Math.PI / 2 + Math.toRadians(0.5);
        in.imuHealthy = true;
        in.imuChangeSinceSeedRad = Math.toRadians(0.3);
        in.pinpointChangeSinceSeedRad = Math.toRadians(0.1);
        in.tagFixValid = true;
        in.tagHeadingRad = Math.PI / 2 + Math.toRadians(1.0);
        in.fusedHeadingRad = Math.PI / 2;
    }

    private boolean loop() {
        t.step();
        gate.observe(odomOk);
        return gate.check(t.ctx, t.sig);
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    /** INIT history: accepted readings before START. */
    private void history() {
        loops(12);
    }

    @Test
    public void allSixHoldingPasses() {
        history();
        assertTrue(loop());
        assertTrue(gate.out().pass);
        assertFalse(gate.out().hold);
        assertEquals(RejectReason.NONE, gate.out().reason);
        assertFalse(t.sig.hold);
    }

    @Test
    public void gateOdomNeedsTenAcceptedLoopsInARow() {
        loops(9);
        assertFalse(gate.out().pass);
        assertEquals(RejectReason.GATE_ODOM, gate.out().reason);
        assertEquals(RejectReason.GATE_ODOM, t.sig.tripReason);
        assertTrue(loop());
    }

    @Test
    public void gateGyro() {
        history();
        in.gyro = GyroState.DRIFTING;
        assertFalse(loop());
        assertEquals(RejectReason.GATE_GYRO, gate.out().reason);
        in.gyro = GyroState.NO_IMU_PODS_ONLY;
        assertTrue("pods-only mode is allowed", loop());
    }

    @Test
    public void gateTurningAtRest() {
        history();
        in.turnRateRadPerS = Math.toRadians(3.0);
        assertFalse(loop());
        assertEquals(RejectReason.GATE_TURNING_AT_REST, gate.out().reason);
        in.drivePowerZero = false;
        assertTrue("only judged with every drive power at 0", loop());
    }

    @Test
    public void gateHeadingOff() {
        history();
        in.headingRad = in.startHeadingRad - Math.toRadians(6.0);
        assertFalse(loop());
        assertEquals(RejectReason.GATE_HEADING_OFF, gate.out().reason);
        in.headingRad = in.startHeadingRad + 2.0 * Math.PI + Math.toRadians(1.0);
        assertTrue("wrapped headings compare by angle", loop());
    }

    @Test
    public void gateImuDisagree() {
        history();
        in.imuChangeSinceSeedRad = Math.toRadians(4.0);
        in.pinpointChangeSinceSeedRad = 0.0;
        assertFalse(loop());
        assertEquals(RejectReason.GATE_IMU_DISAGREE, gate.out().reason);
        in.imuHealthy = false;
        assertTrue("an unhealthy IMU is not a witness", loop());
    }

    @Test
    public void gateTagDisagree() {
        history();
        in.tagHeadingRad = in.fusedHeadingRad + Math.toRadians(5.0);
        assertFalse(loop());
        assertEquals(RejectReason.GATE_TAG_DISAGREE, gate.out().reason);
        in.tagFixValid = false;
        assertTrue("no tag fix is no check", loop());
    }

    @Test
    public void aFailKeepsTheHoldFlagSet() {
        history();
        in.headingRad = in.startHeadingRad + Math.toRadians(8.0);
        for (int i = 0; i < 50; i++) {
            assertFalse(loop());
            assertTrue(gate.out().hold);
            assertFalse("not latched before 2 s", gate.out().latched);
        }
    }

    @Test
    public void aNotReadyThatClearsWithinTwoSecondsReleases() {
        history();
        odomOk = false;
        loops(3); // three refused readings
        assertTrue(gate.out().hold);
        assertEquals(RejectReason.GATE_ODOM, gate.out().reason);
        odomOk = true;
        loops(9);
        assertTrue(gate.out().hold);
        assertTrue(loop());
        assertFalse(gate.out().hold);
        assertFalse(gate.out().latched);
        assertFalse(t.sig.hold);
    }

    @Test
    public void aFailHeldTwoSecondsHoldsForTheRestOfAuto() {
        history();
        in.gyro = GyroState.DRIFTING;
        boolean holdEvent;
        for (int i = 0; i < 100; i++) {
            loop();
            assertFalse("not before 2 s", gate.out().latched);
        }
        loop();
        holdEvent = t.sig.raised(LocSignals.EVT_AUTO_HOLD);
        assertTrue(gate.out().latched);
        assertTrue(holdEvent);
        assertTrue(t.sig.hold);
        assertEquals(RejectReason.GATE_GYRO, t.sig.holdReason);
        in.gyro = GyroState.OK; // the cause clears: the hold does not
        for (int i = 0; i < 500; i++) {
            assertFalse(loop());
            assertTrue(gate.out().hold);
            assertEquals(RejectReason.GATE_GYRO, gate.out().reason);
        }
    }

    @Test
    public void itMustPassBeforeEveryPathInTheFirstThreeSeconds() {
        assertTrue(gate.mustCheck(0.0, false));
        assertTrue(gate.mustCheck(5.0, false));
        assertTrue(gate.mustCheck(2.9, true));
        assertFalse(gate.mustCheck(3.1, true));
    }

    @Test
    public void theOutputIsOnlyTheHoldFlagAndReasonNeverATurn() {
        for (Field f : HeadingGate.Out.class.getFields()) {
            String n = f.getName().toLowerCase(Locale.ROOT);
            assertFalse(f.getName(), n.contains("turn") || n.contains("power") || n.contains("heading")
                    || n.contains("target") || n.contains("cmd"));
        }
        for (java.lang.reflect.Method m : HeadingGate.class.getDeclaredMethods()) {
            for (Class<?> p : m.getParameterTypes()) {
                assertFalse(m.getName(), p.getSimpleName().endsWith("Outputs"));
            }
        }
    }
}
