package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.io.LinkWatch;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.junit.Test;

/**
 * Lift (M5-PLAN.md 1.1 SUPER row; moves the LiftLogicTest and LiftHomingTest cases that are the subsystem's): the
 * Kinetic LIFT control with a profile plus STATIC gravity, no position move without a zero, the run-on end cap (longer
 * while the EH is lost).
 */
public class LiftTest {
    private static final double DT = 0.02;
    private static final double GRAVITY_POWER = 0.04;

    @Test
    public void itIsAKineticLiftThroughThePort() {
        CountingKineticPort port = new CountingKineticPort();
        Lift l = Lift.create(port);
        assertEquals(1, port.mechanismControls);
        assertEquals(KineticMechanismControl.Type.LIFT, l.control().type());
    }

    @Test
    public void goalsAreClampedAndNanTurnsItOff() {
        Lift l = new Lift(null);
        l.goTo(10.0);
        assertEquals(Lift.SOFT_HIGH_M, l.goalM(), 0.0);
        l.goTo(-1.0);
        assertEquals(Lift.SOFT_LOW_M, l.goalM(), 0.0);
        l.goTo(Double.NaN);
        assertEquals(Lift.Mode.OFF, l.mode());
    }

    @Test
    public void noPositionMoveWithoutAZero() {
        Lift l = new Lift(null);
        l.goTo(0.1);
        assertEquals(0.0, l.update(0, 0, 0.0, false, 12.0, DT), 0.0);
        assertTrue(Double.isNaN(l.positionM()));
    }

    @Test
    public void itReachesAGoalAgainstGravityAndHolds() {
        Lift l = new Lift(null);
        double goal = Math.min(0.1, Lift.SOFT_HIGH_M);
        l.goTo(goal);
        double x = 0.0;
        double v = 0.0;
        boolean at = false;
        for (int k = 0; k < 400; k++) {
            long counts = Math.round(x * Lift.COUNTS_PER_M);
            double p = l.update(counts, 0, v * Lift.COUNTS_PER_M, true, 12.0, DT);
            assertTrue(Math.abs(p) <= l.maxPower + 1e-12);
            double target = (p - GRAVITY_POWER) * Lift.FREE_SPEED_MPS;
            v += (target - v) * Math.min(1.0, DT / 0.05);
            x = Math.max(0.0, Math.min(Lift.TRAVEL_M, x + v * DT));
            at |= l.atTarget();
        }
        assertTrue(at);
        assertEquals(goal, x, 0.003);
        assertEquals("holding needs the gravity term", GRAVITY_POWER, l.lastPower(), 0.03);
    }

    @Test
    public void theEndCapSlowsItNearTheEnds() {
        Lift l = new Lift(null);
        assertEquals(0.5, l.endCap(0.5, Lift.TRAVEL_M / 2.0), 0.0);
        double near = l.endCap(0.9, Lift.TRAVEL_M - l.endZoneM / 2.0);
        assertTrue(near < 0.9 && near >= 0.0);
        assertEquals(0.0, l.endCap(0.9, Lift.TRAVEL_M - l.endMarginM / 2.0), 0.0);
        assertEquals(0.0, l.endCap(-0.9, l.endMarginM / 2.0), 0.0);
        assertEquals(0.0, l.endCap(0.5, Double.NaN), 0.0);
        double before = l.endCap(0.9, Lift.TRAVEL_M - l.endZoneM / 2.0);
        l.ehLost(true);
        assertEquals(l.loopWorstS + LinkWatch.PROBE_MAX_MS / 1000.0 + l.ehWatchdogS, l.runOnS(), 1e-12);
        assertTrue(l.endCap(0.9, Lift.TRAVEL_M - l.endZoneM / 2.0) <= before);
    }

    @Test
    public void powerWithoutAZeroPassesClamped() {
        Lift l = new Lift(null);
        l.power(-0.3);
        assertEquals(-0.3, l.update(500, 0, 0.0, false, 12.0, DT), 1e-12);
        l.power(5.0);
        assertEquals(l.maxPower, l.update(500, 0, 0.0, false, 12.0, DT), 1e-12);
        l.power(Double.NaN);
        assertEquals(0.0, l.update(500, 0, 0.0, false, 12.0, DT), 0.0);
        l.off();
        assertEquals(0.0, l.update(500, 0, 0.0, true, 12.0, DT), 0.0);
    }
}
