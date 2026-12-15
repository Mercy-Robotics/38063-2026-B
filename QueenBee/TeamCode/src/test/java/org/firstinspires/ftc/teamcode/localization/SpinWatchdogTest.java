package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.junit.Before;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.6 and 18.1, TEST-PLAN.md 4.7 ({@code SpinWatchdogTest}, M3-PLAN.md 1.1; AUTO-SPIN.md 6.1): both
 * trip rules on synthetic traces, and no trip on a planned 180 deg pre-turn, a hard turn that makes progress, or a TeleOp
 * spin.
 */
public class SpinWatchdogTest {
    private SpinFixtures.Trace t;
    private SpinWatchdog w;
    private final DriveOutputs cmd = new DriveOutputs();
    private double errRad;
    private double pathTurnRadPerS;
    private double speedMps;
    private boolean imuHealthy = true;
    private boolean auto = true;
    private int tripEvents;

    @Before
    public void setUp() {
        SpinFixtures.defaults();
        t = new SpinFixtures.Trace();
        t.device = false;
        t.imuEvery = 5;
        w = new SpinWatchdog(SpinFixtures.view());
    }

    /** A pure turn command (counter-clockwise positive), in the {@code MecanumMath} mix. */
    private void turn(double p) {
        cmd.setAll(-p, -p, p, p, DriveOutputs.Source.PEDRO);
    }

    private void loop() {
        t.step();
        w.process(cmd, errRad, pathTurnRadPerS, speedMps, t.imu, imuHealthy, auto, t.ctx, t.sig);
        if (w.out().tripEvent) {
            tripEvents++;
        }
    }

    private void seconds(double s) {
        int n = (int) Math.round(s / t.loopS);
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    @Test
    public void theTurnCommandIsTheMecanumTurnPart() {
        turn(0.9);
        assertEquals(0.9, SpinWatchdog.turnOf(cmd), 1e-12);
        cmd.setAll(0.5, 0.5, 0.5, 0.5, DriveOutputs.Source.PEDRO); // forward
        assertEquals(0.0, SpinWatchdog.turnOf(cmd), 1e-12);
        cmd.setAll(0.5, -0.5, -0.5, 0.5, DriveOutputs.Source.PEDRO); // strafe
        assertEquals(0.0, SpinWatchdog.turnOf(cmd), 1e-12);
    }

    @Test
    public void aSaturatedTurnWithNoProgressTrips() {
        turn(1.0);
        errRad = Math.toRadians(90.0); // the heading is frozen: the error never shrinks
        seconds(1.44);
        assertEquals(0, tripEvents);
        seconds(0.1);
        assertEquals(1, tripEvents);
        assertTrue(w.out().tripped);
        assertTrue(w.out().byNoProgress);
        assertTrue(t.sig.hold);
        assertEquals(RejectReason.SPIN_WATCHDOG, t.sig.holdReason);
        assertTrue(t.sig.raised(LocSignals.EVT_SPIN_WATCHDOG) || w.out().tripped);
        seconds(5.0);
        assertEquals("latched: one trip", 1, tripEvents);
    }

    @Test
    public void aTurnUnderTheSaturationLimitNeverTripsRuleOne() {
        turn(0.7);
        errRad = Math.toRadians(90.0);
        seconds(5.0);
        assertEquals(0, tripEvents);
    }

    @Test
    public void aPlannedHalfTurnPreTurnNeverTrips() {
        turn(1.0);
        errRad = Math.PI;
        t.turnRadPerS = Math.toRadians(250.0);
        pathTurnRadPerS = Math.toRadians(250.0); // the path asks for the turn
        while (errRad > Math.toRadians(10.0)) {
            errRad -= Math.toRadians(250.0) * t.loopS;
            loop();
        }
        turn(0.3);
        t.turnRadPerS = 0.0;
        pathTurnRadPerS = 0.0;
        errRad = 0.0;
        seconds(3.0);
        assertEquals(0, tripEvents);
        assertFalse(t.sig.hold);
    }

    @Test
    public void aHardTurnThatMakesProgressNeverTrips() {
        turn(1.0);
        errRad = Math.toRadians(170.0);
        pathTurnRadPerS = Math.toRadians(30.0);
        for (int i = 0; i < 250; i++) { // 5 s at 15 deg/s: a 5 deg shrink every third of a second
            errRad -= Math.toRadians(15.0) * t.loopS;
            loop();
        }
        assertEquals(0, tripEvents);
    }

    @Test
    public void aTeleOpSpinNeverTrips() {
        auto = false;
        turn(1.0);
        errRad = Math.toRadians(90.0);
        t.turnRadPerS = Math.toRadians(300.0);
        seconds(10.0);
        assertEquals("a TeleOp spin is the driver's", 0, tripEvents);
        assertFalse(t.sig.hold);
    }

    @Test
    public void turningInPlaceOnTheImuTrips() {
        turn(0.0);
        t.turnRadPerS = Math.toRadians(120.0); // the IMU sees a spin the path never asked for
        seconds(0.96);
        assertEquals(0, tripEvents);
        seconds(0.2);
        assertEquals(1, tripEvents);
        assertFalse(w.out().byNoProgress);
        assertTrue(t.sig.hold);
        assertEquals(RejectReason.SPIN_WATCHDOG, t.sig.holdReason);
    }

    @Test
    public void anUnhealthyImuNeverTripsRuleTwo() {
        imuHealthy = false;
        t.turnRadPerS = Math.toRadians(120.0);
        seconds(5.0);
        assertEquals(0, tripEvents);
    }

    @Test
    public void aFastTurnThePathAsksForOrWhileDrivingIsNotInPlace() {
        t.turnRadPerS = Math.toRadians(120.0);
        pathTurnRadPerS = Math.toRadians(100.0);
        seconds(3.0);
        assertEquals(0, tripEvents);
        pathTurnRadPerS = 0.0;
        speedMps = 0.8;
        seconds(3.0);
        assertEquals(0, tripEvents);
    }
}
