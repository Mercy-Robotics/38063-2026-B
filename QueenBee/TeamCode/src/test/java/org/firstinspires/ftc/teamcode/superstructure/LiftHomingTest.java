package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning.Lift;
import org.junit.Test;

/**
 * Rule 20 for the lift: homing on the lower hard stop by stall (no switch), a FAULT on a timeout or on power with no encoder
 * motion, the carried-zero check, and the soft limits (SOFT_MIN_MM to SOFT_MAX_MM). Restored by the M0 review (rules m6):
 * LiftLogic keeps its HOMING and FAULT paths (homing runs after START only, never in INIT), so the test travels with it
 * (PORT-MAP.md P5) until LiftLogic adapts in M5.
 */
public class LiftHomingTest {
    private static final double DT = 0.02;

    /** Runs homing with a lift that falls at {@code ticksPerSec} until the stop at {@code stopTicks} (none if NaN). */
    private static double home(LiftLogic l, double startTicks, double stopTicks, double ticksPerSec, double maxSec) {
        double ticks = startTicks;
        double t = 0.0;
        l.startHoming(t);
        while (t < maxSec && l.state() == LiftLogic.State.HOMING) {
            t += DT;
            l.update(ticks, t);
            if (l.power() < 0) {
                ticks -= ticksPerSec * DT;
                if (!Double.isNaN(stopTicks)) {
                    ticks = Math.max(stopTicks, ticks);
                }
            }
        }
        return t;
    }

    @Test
    public void stallZerosAtTheStallReading() {
        LiftLogic l = new LiftLogic();
        home(l, 900.0, 120.0, 300.0, 10.0);
        assertEquals(LiftLogic.State.READY, l.state());
        assertEquals(120.0, l.zeroTicks(), 1e-9);
        assertEquals(0.0, l.power(), 1e-9);
        assertTrue(l.down());
    }

    @Test
    public void aLiftAlreadyOnItsStopZerosAfterTheStallTime() {
        LiftLogic l = new LiftLogic();
        double t = home(l, 55.0, 55.0, 300.0, 10.0);
        assertEquals(LiftLogic.State.READY, l.state());
        assertEquals(55.0, l.zeroTicks(), 1e-9);
        assertTrue(t >= Lift.HOME_SPINUP_SEC + Lift.HOME_STALL_SEC - 1e-9);
        assertTrue(t <= Lift.HOME_SPINUP_SEC + Lift.HOME_STALL_SEC + 3 * DT);
    }

    @Test
    public void noStallBeforeTheTimeoutIsAFault() {
        LiftLogic l = new LiftLogic();
        double t = home(l, 0.0, Double.NaN, 300.0, 10.0);  // no lower stop: it never stalls
        assertEquals(LiftLogic.State.FAULT, l.state());
        assertEquals(0.0, l.power(), 1e-9);
        assertTrue(l.faultReason().contains("timeout"));
        assertTrue(t > Lift.HOME_TIMEOUT_SEC);
        // Every request is ignored in FAULT.
        l.request(LiftLogic.Request.RAISE, 0.0, true, true, t);
        l.update(0.0, t + DT);
        assertEquals(0.0, l.power(), 1e-9);
        assertFalse(l.atTarget());
        // A re-home clears the FAULT when it finds the stop.
        home(l, 300.0, 100.0, 300.0, 10.0);
        assertEquals(LiftLogic.State.READY, l.state());
        assertEquals("", l.faultReason());
    }

    @Test
    public void rehomeFromReadyWorks() {
        LiftLogic l = new LiftLogic();
        l.zeroHere(0.0);
        assertEquals(LiftLogic.State.READY, l.state());
        home(l, 40.0, 40.0, 300.0, 10.0);  // the AUTO PLAY confirm, or a MANUAL re-home
        assertEquals(LiftLogic.State.READY, l.state());
        assertEquals(40.0, l.zeroTicks(), 1e-9);
    }

    @Test
    public void carriedZeroIsKeptOnlyIfTheDeckReadsOnItsStop() {
        LiftLogic ok = new LiftLogic();
        assertTrue(ok.acceptCarriedZero(1000.0, 1000.0 + 2.0 * Lift.TICKS_PER_MM));
        assertEquals(LiftLogic.State.READY, ok.state());
        assertEquals(1000.0, ok.zeroTicks(), 1e-9);

        // Expansion Hub encoder reset (ticks back near 0): the carried zero would put the deck 200 mm below its stop.
        LiftLogic reset = new LiftLogic();
        assertFalse(reset.acceptCarriedZero(1000.0, 40.0));
        assertEquals(LiftLogic.State.UNHOMED, reset.state());
        // PLAY then homes it on the stop.
        home(reset, 40.0, 40.0, 300.0, 10.0);
        assertEquals(LiftLogic.State.READY, reset.state());
        assertEquals(40.0, reset.zeroTicks(), 1e-9);

        // Lift left raised: also re-homed.
        LiftLogic raised = new LiftLogic();
        assertFalse(raised.acceptCarriedZero(0.0, 140.0 * Lift.TICKS_PER_MM));
    }

    @Test
    public void aTunedRaiseIsClampedToTheSoftMaximum() {
        double up = Lift.UP_MM;
        double down = Lift.DOWN_MM;
        try {
            Lift.UP_MM = 200.0;
            Lift.DOWN_MM = -30.0;
            LiftLogic l = new LiftLogic();
            l.zeroHere(0.0);
            l.request(LiftLogic.Request.RAISE, 0.0, true, true, 0.0);
            assertEquals(Lift.SOFT_MAX_MM, l.targetMm(), 1e-9);
            l.request(LiftLogic.Request.LOWER_FORCED, 0.0, true, true, 1.0);
            assertEquals(Lift.SOFT_MIN_MM, l.targetMm(), 1e-9);
        } finally {
            Lift.UP_MM = up;
            Lift.DOWN_MM = down;
        }
        assertTrue(Lift.SOFT_MAX_MM < Lift.TRAVEL_MM);
        assertEquals(Lift.SOFT_MAX_MM, LiftLogic.clampTarget(Lift.TRAVEL_MM), 1e-9);
    }

    @Test
    public void noUpwardPowerAtOrAboveTheSoftMaximum() {
        LiftLogic l = new LiftLogic();
        l.zeroHere(0.0);
        l.request(LiftLogic.Request.RAISE, 0.0, true, true, 0.0);
        l.update((Lift.SOFT_MAX_MM + 1.0) * Lift.TICKS_PER_MM, 0.02);
        assertTrue(l.power() <= 0.0);
        l.update((Lift.SOFT_MAX_MM - 20.0) * Lift.TICKS_PER_MM, 0.04);
        assertTrue(l.power() > 0.0);
        assertEquals(0.0, LiftLogic.limit(0.5, Lift.SOFT_MAX_MM), 1e-9);
        assertEquals(-0.5, LiftLogic.limit(-0.5, Lift.SOFT_MAX_MM), 1e-9);
        assertEquals(0.0, LiftLogic.limit(-0.5, Lift.SOFT_MIN_MM - 1.0), 1e-9);
    }

    @Test
    public void powerWithNoEncoderMotionIsAFault() {
        LiftLogic l = new LiftLogic();
        l.zeroHere(0.0);
        l.request(LiftLogic.Request.RAISE, 0.0, true, true, 0.0);
        double t = 0.0;
        while (t < Lift.MOTION_CHECK_SEC + 0.2 && l.state() == LiftLogic.State.READY) {
            t += DT;
            l.update(0.0, t);  // the encoder lead is off: the reading never changes
        }
        assertEquals(LiftLogic.State.FAULT, l.state());
        assertEquals(0.0, l.power(), 1e-9);
        assertTrue(l.faultReason().contains("does not move"));
    }
}
