package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * The M5 review fixes at the machine and superstructure level (docs/m5/M5-REPORT.md, Review fixes): the INIT count
 * entry is applied in INIT only; a slow spin-up is no jam while a stuck motor still is; a dip-only shot takes the head
 * off the queue; an S2 fault stages from the count; the right pocket is EMPTY only for an INIT entry of 0 and UNKNOWN
 * once the intake runs; a halted gate crank is not closed; the driver's hold clears a jam fault.
 */
public class ReviewFixesTest {
    private static final double DT = 0.02;

    // ------------------------------------------------------------------------------------------- the count entry

    @Test
    public void anEntryResentAfterStartIsIgnored() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.req.countEntry = 2;
        r.loop();
        assertEquals(2, r.s().heldCount);
        r.req.initConfirm = false;
        r.in.match.phase = org.firstinspires.ftc.teamcode.io.MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.countEntry = 0; // a source that re-sends an entry in PLAY (blocker 1)
        for (int i = 0; i < 5; i++) {
            r.loop();
        }
        assertEquals(2, r.s().heldCount);
        assertTrue(r.s().countKnown);
    }

    @Test
    public void theRightPocketIsEmptyOnlyForAnInitEntryOfZero() {
        SuperRig zero = new SuperRig();
        zero.startTeleOp(); // entry 0
        zero.loop();
        assertEquals(SuperState.Pocket.EMPTY, zero.s().pocketRight);

        SuperRig two = new SuperRig();
        two.req.initConfirm = true;
        two.req.countEntry = 2;
        two.loop();
        assertEquals(SuperState.Pocket.UNKNOWN, two.s().pocketRight);
    }

    @Test
    public void theRightPocketTurnsUnknownOnceTheIntakeRuns() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.loop();
        assertEquals(SuperState.Pocket.EMPTY, r.s().pocketRight);
        r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
        boolean ran = false;
        for (int i = 0; i < 30; i++) {
            r.loop();
            ran |= r.out.intake.rollerPower > 0.0;
        }
        assertTrue("the intake never ran forward", ran);
        assertEquals(SuperState.Pocket.UNKNOWN, r.s().pocketRight);
    }

    // ------------------------------------------------------------------------------------------- JamWatch

    @Test
    public void aSlowSpinUpIsNoJam() {
        JamWatch j = new JamWatch("Flywheel", 9.2);
        double expected = 100.0;
        double t = 0.0;
        boolean jam = false;
        // 20% at 0.25 s, 90% at 1.2 s: a heavy wheel coming up to speed
        while (t < 2.0) {
            t += DT;
            double frac = t < 0.25 ? 0.8 * t : Math.min(1.0, 0.2 + 0.7 * (t - 0.25) / 0.95);
            j.update(t, 1.0, expected, frac * expected, false, 12.0, false, frac < 0.9);
            jam |= j.result() == JamWatch.Result.JAM || j.event() == JamWatch.Event.JAM_ENC_LOW_POWER;
        }
        assertFalse("a normal spin-up was called a jam", jam);
        assertFalse(j.faulted());
    }

    @Test
    public void aStuckWheelStillJamsAfterTheSpinUpMask() {
        JamWatch j = new JamWatch("Flywheel", 9.2);
        double t = 0.0;
        boolean jam = false;
        while (t < 3.5 && !jam) {
            t += DT;
            j.update(t, 1.0, 100.0, 0.0, false, 12.0, false, true);
            jam = j.result() == JamWatch.Result.JAM;
        }
        assertTrue("a wheel that never turns must still jam", jam);
        assertTrue("not before the spin-up mask", t > j.spinUpMaskS);
    }

    @Test
    public void aRollerStartingFromRestIsNoJam() {
        JamWatch j = new JamWatch("Intake", 9.2);
        double t = 0.0;
        boolean jam = false;
        j.update(t, 0.0, 0.0, 0.0, false, 12.0, false, false);
        // the step from 0 to 1: the encoder reads 0 for the first 0.28 s (inside the 0.3 s step mask)
        while (t < 1.5) {
            t += DT;
            double speed = t < 0.28 ? 0.0 : 100.0;
            j.update(t, 1.0, 100.0, speed, false, 12.0, false, false);
            jam |= j.result() == JamWatch.Result.JAM;
        }
        assertFalse("a roller start was called a jam", jam);
    }

    @Test
    public void theDriverHoldClearsAJamFault() {
        JamWatch j = new JamWatch("Intake", 9.2);
        double t = 0.0;
        while (t < 30.0 && !j.faulted()) {
            t += DT;
            j.update(t, 1.0, 100.0, 0.0, true, 12.0, false, false);
            j.apply(t, 1.0);
        }
        assertTrue(j.faulted());
        assertEquals(0.0, j.apply(t, 1.0), 0.0);
        j.clearFaultByDriver();
        assertFalse(j.faulted());
        assertFalse(j.clearing());
        assertEquals(1.0, j.apply(t + DT, 1.0), 0.0);
    }

    // ------------------------------------------------------------------------------------------- the queue

    @Test
    public void aDipOnlyShotTakesTheHeadOff() {
        IndexMachine m = new IndexMachine();
        SuperState s = new SuperState();
        IndexMachine.In in = new IndexMachine.In();
        m.reset(s);
        in.countEntry = 2;
        in.tS = 0.0;
        m.update(in, s);
        in.countEntry = -1;
        assertEquals(2, s.heldCount);
        in.dipShot = true;
        in.tS = DT;
        m.update(in, s);
        assertEquals(1, s.heldCount);
        assertTrue(m.ballOut());
        in.dipShot = false;
        in.tS = 2 * DT;
        m.update(in, s);
        assertEquals("one dip takes one ball", 1, s.heldCount);
    }

    @Test
    public void anS2FaultStagesFromTheCount() {
        IndexMachine m = new IndexMachine();
        SuperState s = new SuperState();
        IndexMachine.In in = new IndexMachine.In();
        m.reset(s);
        in.countEntry = 1;
        in.s2Fault = true;
        in.s2Blocked = false;
        m.update(in, s);
        assertTrue("a known count stages with S2 faulted", s.ballStaged);
        in.countEntry = -1;
        in.dipShot = true;
        in.tS = DT;
        m.update(in, s);
        assertEquals(0, s.heldCount);
        in.dipShot = false;
        in.tS = 2 * DT;
        m.update(in, s);
        assertFalse("an empty robot has nothing staged", s.ballStaged);
    }

    // ------------------------------------------------------------------------------------------- the gate

    @Test
    public void aHaltedTurnIsNotClosed() {
        GateCrank g = new GateCrank();
        g.rephase();
        assertTrue(g.closed());
        double t = 0.0;
        assertTrue(g.feed(t, false));
        for (int i = 0; i < 5; i++) {
            t += DT;
            g.update(t, DT, false, true);
        }
        assertEquals(GateCrank.State.TURNING, g.state());
        g.halt();
        assertNotEquals(GateCrank.State.TURNING, g.state());
        assertFalse("a crank left half-turned is not closed", g.closed());
    }

    // ------------------------------------------------------------------------------------------- G404 and the clamps

    @Test
    public void aRuleStopCutsEveryMechanismWithBallsHeld() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.req.countEntry = 2;
        r.loop();
        r.req.initConfirm = false;
        r.req.countEntry = Requests.NO_COUNT_ENTRY;
        r.in.match.phase = org.firstinspires.ftc.teamcode.io.MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        for (int i = 0; i < 10; i++) {
            r.loop();
        }
        // 0:00.3 (G404): the TeleOp asks a RULE stop; every mechanism output is 0 at once
        r.req.ask(Goal.IDLE, Requests.Source.RULE);
        r.loop();
        assertEquals(0.0, r.out.turret.power, 0.0);
        assertEquals(0.0, r.out.shooter.wheelPower, 0.0);
        assertEquals(0.0, r.out.intake.rollerPower, 0.0);
        assertEquals(0.0, r.out.indexer.rollerPower, 0.0);
        assertEquals(0.0, r.out.lift.power, 0.0);
    }

    @Test
    public void anUnknownTurretAngleFailsTheHoodAndShovelChecksClosed() {
        ClearanceClamp c = new ClearanceClamp();
        double hood = Math.toRadians(60.0);
        assertTrue(Double.isNaN(c.clampHood(hood, hood, 0.0, Double.NaN, Double.NaN, ShovelPose.STOW)));
        assertFalse(c.shovelAllowed(ShovelPose.STOW, ShovelPose.STOW, 0.0, 0.0, Double.NaN, hood));
    }
}
