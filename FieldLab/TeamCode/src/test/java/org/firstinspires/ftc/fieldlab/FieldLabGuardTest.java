package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The one button rule, the place prompts, the countdowns, and the power clamp (TEST-PLAN.md 8.2; M2-PLAN.md 1.1). */
public class FieldLabGuardTest {
    private static final long S = 1_000_000_000L;

    private int zeroes;

    private FieldLabGuard guard(FieldLabGuard.Kind kind, FieldLabGuard.Place place, int keys) {
        return new FieldLabGuard(kind, place, keys, () -> zeroes++);
    }

    /** Arms the guard (all buttons released once) at t = 0. */
    private static void arm(FieldLabGuard g) {
        g.update(0, 0);
    }

    private static void press(FieldLabGuard g, long t, int button) {
        g.update(t, button);
        g.update(t + 1, 0);
    }

    @Test
    public void promptsAreTheDesignTexts() {
        assertEquals("Robot on blocks? (A to confirm)", FieldLabGuard.Place.BLOCKS.prompt);
        assertEquals("Floor test, user present? (A to confirm)", FieldLabGuard.Place.FLOOR.prompt);
        assertNull(FieldLabGuard.Place.NONE.prompt);
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.BLOCKS, 0);
        assertEquals(FieldLabGuard.State.CONFIRM, g.state());
        assertEquals(FieldLabGuard.PROMPT_BLOCKS, g.statusLine());
        FieldLabGuard f = guard(FieldLabGuard.Kind.STAND_BACK, FieldLabGuard.Place.FLOOR, 0);
        assertEquals(FieldLabGuard.PROMPT_FLOOR, f.statusLine());
    }

    @Test
    public void aConfirmsAndNothingRunsBeforeStart() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.BLOCKS, 0);
        arm(g);
        assertEquals(0.0, g.clamp(0.5), 0.0);
        press(g, 1, FieldLabGuard.A);
        assertEquals(FieldLabGuard.State.READY, g.state());
        assertEquals(0.0, g.clamp(0.5), 0.0);
        g.begin(2);
        assertEquals(FieldLabGuard.State.RUNNING, g.state());
        assertEquals(0.5, g.clamp(0.5), 0.0);
    }

    @Test
    public void anUnconfirmedGuardKeepsAskingAfterStart() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.BLOCKS, 0);
        arm(g);
        g.begin(1);
        assertEquals(FieldLabGuard.State.CONFIRM, g.state());
        press(g, 2, FieldLabGuard.A);
        assertTrue(g.running());
    }

    @Test
    public void readWithoutAPromptRunsAtStart() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        assertEquals(FieldLabGuard.State.READY, g.state());
        g.begin(1);
        assertTrue(g.running());
    }

    @Test
    public void standBackCountsDownThreeSeconds() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.STAND_BACK, FieldLabGuard.Place.BLOCKS, 0);
        assertEquals(3.0, FieldLabGuard.Kind.STAND_BACK.countdownS, 0.0);
        arm(g);
        g.begin(0);
        press(g, 10, FieldLabGuard.A);
        assertEquals(FieldLabGuard.State.COUNTDOWN, g.state());
        assertEquals(3, g.secondsLeft());
        assertEquals(0.0, g.clamp(0.3), 0.0);
        g.update(10 + 2 * S, 0);
        assertEquals(1, g.secondsLeft());
        assertEquals(FieldLabGuard.State.COUNTDOWN, g.state());
        g.update(10 + 3 * S - 1, 0);
        assertEquals(FieldLabGuard.State.COUNTDOWN, g.state());
        g.update(10 + 3 * S, 0);
        assertTrue(g.running());
        assertEquals(0.3, g.clamp(0.3), 0.0);
    }

    @Test
    public void walkUpCountsDownTenSecondsAfterStart() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.WALK_UP, FieldLabGuard.Place.FLOOR, 0);
        assertEquals(10.0, FieldLabGuard.Kind.WALK_UP.countdownS, 0.0);
        arm(g);
        press(g, 1, FieldLabGuard.A); // confirmed in INIT: the countdown waits for START
        g.update(20 * S, 0);
        assertEquals(FieldLabGuard.State.READY, g.state());
        g.begin(20 * S);
        assertEquals(FieldLabGuard.State.COUNTDOWN, g.state());
        assertEquals(10, g.secondsLeft());
        g.update(30 * S - 1, 0);
        assertFalse(g.running());
        g.update(30 * S, 0);
        assertTrue(g.running());
    }

    @Test
    public void handAndReadHaveNoCountdown() {
        assertEquals(0.0, FieldLabGuard.Kind.READ.countdownS, 0.0);
        assertEquals(0.0, FieldLabGuard.Kind.HAND.countdownS, 0.0);
        FieldLabGuard g = guard(FieldLabGuard.Kind.HAND, FieldLabGuard.Place.BLOCKS, 0);
        arm(g);
        g.begin(0);
        press(g, 1, FieldLabGuard.A);
        assertTrue(g.running());
    }

    @Test
    public void xBAndBackAlwaysStop() {
        for (int key : new int[] {FieldLabGuard.X, FieldLabGuard.B, FieldLabGuard.BACK}) {
            // Even declared, even before arming, even during the countdown.
            FieldLabGuard g = guard(FieldLabGuard.Kind.STAND_BACK, FieldLabGuard.Place.NONE, key);
            g.begin(0);
            zeroes = 0;
            g.update(1, key);
            assertTrue(FieldLabGuard.name(key), g.stopped());
            assertTrue(zeroes > 0);
            assertEquals(0.0, g.clamp(0.5), 0.0);
        }
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        g.update(2, FieldLabGuard.BACK);
        assertEquals("BACK pressed", g.stopReason());
    }

    @Test
    public void anyOtherButtonStopsUnlessDeclared() {
        int[] others = {FieldLabGuard.Y, FieldLabGuard.START, FieldLabGuard.GUIDE, FieldLabGuard.DPAD_UP,
            FieldLabGuard.DPAD_DOWN, FieldLabGuard.DPAD_LEFT, FieldLabGuard.DPAD_RIGHT, FieldLabGuard.LB,
            FieldLabGuard.RB, FieldLabGuard.LS, FieldLabGuard.RS, FieldLabGuard.LT, FieldLabGuard.RT,
            FieldLabGuard.TOUCHPAD};
        for (int key : others) {
            FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
            arm(g);
            g.begin(1);
            g.update(2, key);
            assertTrue(FieldLabGuard.name(key), g.stopped());
            assertTrue(g.stopReason().startsWith("undeclared button"));
            FieldLabGuard d = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, key);
            arm(d);
            d.begin(1);
            d.update(2, key);
            assertTrue(FieldLabGuard.name(key), d.running());
            assertTrue(d.pressed(key));
            d.update(3, key);
            assertFalse("an edge, not a level", d.pressed(key));
        }
    }

    @Test
    public void aNeverStops() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        g.update(2, FieldLabGuard.A);
        assertTrue(g.running());
        assertTrue(g.pressed(FieldLabGuard.A));
    }

    @Test
    public void buttonsHeldAtTheStartAreIgnoredUntilReleased() {
        // A gamepad bind (START + A) held when the card starts is not a press.
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.BLOCKS, 0);
        g.update(0, FieldLabGuard.START | FieldLabGuard.A);
        assertEquals(FieldLabGuard.State.CONFIRM, g.state());
        g.update(1, 0);
        g.update(2, FieldLabGuard.START);
        assertTrue(g.stopped());
    }

    @Test
    public void stopIsForGoodAndZeroesOnEveryUpdate() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        g.stop("heading disagreement");
        g.stop("second reason");
        assertEquals("heading disagreement", g.stopReason());
        zeroes = 0;
        g.update(5, 0);
        g.update(6, FieldLabGuard.A);
        assertTrue(g.stopped());
        assertEquals(2, zeroes);
        g.configure(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        assertTrue("a new step never un-stops", g.stopped());
        assertTrue(g.statusLine().startsWith("STOPPED: heading disagreement"));
    }

    @Test
    public void theClampIsPointSixUnlessTheCardNamesAnother() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        assertEquals(0.6, FieldLabGuard.DEFAULT_CLAMP, 0.0);
        assertEquals(0.6, g.clamp(1.0), 0.0);
        assertEquals(-0.6, g.clamp(-0.9), 0.0);
        assertEquals(0.0, g.clamp(Double.NaN), 0.0);
        g.setClamp(FieldLabGuard.TURN_CLAMP);
        assertEquals(0.4, FieldLabGuard.TURN_CLAMP, 0.0);
        assertEquals(0.4, g.clamp(0.6), 0.0);
        assertEquals(-0.4, g.clamp(-1.0), 0.0);
        g.setClamp(1.5);
        assertEquals("an out-of-range clamp is refused", 0.4, g.clampLimit(), 0.0);
        g.setClamp(0.0);
        assertEquals(0.4, g.clampLimit(), 0.0);
    }

    @Test
    public void questionsAreAnsweredWithA() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        g.ask("Pull the RS-485 cable, then press A");
        assertEquals("Pull the RS-485 cable, then press A", g.statusLine());
        assertFalse(g.answered());
        press(g, 2, FieldLabGuard.A);
        assertTrue(g.answered());
        assertFalse("answered once", g.answered());
        assertNull(g.question());
    }

    @Test
    public void aNewStepPromptsAgain() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.BLOCKS, 0);
        arm(g);
        g.begin(1);
        press(g, 2, FieldLabGuard.A);
        assertTrue(g.running());
        g.configure(FieldLabGuard.Kind.STAND_BACK, FieldLabGuard.Place.FLOOR, FieldLabGuard.DPAD);
        assertEquals(FieldLabGuard.State.CONFIRM, g.state());
        press(g, 10, FieldLabGuard.A);
        assertEquals(FieldLabGuard.State.COUNTDOWN, g.state());
        g.update(10 + 3 * S, 0);
        assertTrue(g.running());
        g.update(10 + 3 * S + 1, FieldLabGuard.DPAD_LEFT);
        assertTrue("declared in the new step", g.running());
    }

    @Test
    public void declaringAStopKeyNeverMakesItSafe() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, FieldLabGuard.STOP_KEYS);
        arm(g);
        g.begin(1);
        g.update(2, FieldLabGuard.X);
        assertTrue(g.stopped());
    }

    @Test
    public void theStopKeysWorkOnGamepadTwo() {
        for (int key : new int[]{FieldLabGuard.X, FieldLabGuard.B, FieldLabGuard.BACK}) {
            FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
            arm(g);
            g.begin(1);
            assertTrue(g.running());
            g.update(2, FieldLabGuard.merge(0, key));
            assertTrue(FieldLabGuard.name(key) + " on gamepad 2 stops", g.stopped());
            assertEquals(0.0, g.clamp(0.5), 0.0);
        }
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, FieldLabGuard.DPAD);
        arm(g);
        g.begin(1);
        g.update(2, FieldLabGuard.merge(FieldLabGuard.DPAD_UP, FieldLabGuard.Y));
        assertTrue("an undeclared button on gamepad 2 stops too", g.stopped());
    }

    @Test
    public void theStallStopTripsAfterPhaseCsTime() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        long t = 2 * S;
        assertFalse("low power never stalls", g.mustStop(t, 0.2, 0.0, 5.0));
        assertFalse(g.mustStop(t + S, 0.2, 0.0, 5.0));
        assertFalse("turning fast is not a stall", g.mustStop(t + 2 * S, 0.4, 90.0, 5.0));
        assertFalse(g.mustStop(t + 3 * S, 0.4, 90.0, 5.0));
        long s0 = 10 * S;
        assertFalse(g.mustStop(s0, -0.35, 1.0, 5.0));
        assertFalse(g.mustStop(s0 + S / 2, -0.35, 1.0, 5.0));
        assertFalse("a speed back over the floor restarts the time", g.mustStop(s0 + S * 6 / 10, 0.35, 50.0, 5.0));
        assertFalse(g.mustStop(s0 + S * 7 / 10, 0.35, 1.0, 5.0));
        assertFalse(g.mustStop(s0 + S * 14 / 10, 0.35, 1.0, 5.0));
        assertTrue(g.mustStop(s0 + S * 15 / 10, 0.35, 1.0, 5.0));
        assertTrue(g.stopped());
        assertTrue(g.stopReason(), g.stopReason().startsWith("stall"));
        assertEquals(0.0, g.clamp(0.35), 0.0);
        assertTrue(zeroes > 0);
    }

    @Test
    public void anUnreadableSpeedCountsAsAStall() {
        FieldLabGuard g = guard(FieldLabGuard.Kind.READ, FieldLabGuard.Place.NONE, 0);
        arm(g);
        g.begin(1);
        assertFalse(g.mustStop(S, 0.4, Double.NaN, 5.0));
        assertTrue("a frozen or failed sensor at high power stops", g.mustStop(S + S, 0.4, Double.NaN, 5.0));
    }
}
