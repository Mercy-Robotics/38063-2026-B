package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/**
 * PORT-MAP.md 6.6 through {@link DriverIntent} (ported from {@code ManualRulesTest} and {@code UnjamControlsTest}): holds,
 * not toggles; a jam beats SCORE beats PARK beats FLOWER beats COLLECT; the reverse holds work in every mode; the
 * default goal; the INIT jobs.
 */
public class RequestPriorityTest {
    private static TeleOpRig playing() {
        TeleOpRig r = new TeleOpRig().play();
        r.step();
        return r;
    }

    @Test
    public void holdsAreHoldsNotToggles() {
        TeleOpRig r = playing();
        Requests q = r.hold(0, GamepadInputs.RIGHT_BUMPER).step();
        assertSame(Goal.COLLECT, q.goal());
        assertSame(Requests.Source.DRIVER, q.goalSource());
        assertTrue(r.intent().collecting());
        q = r.releaseAll().step();
        assertTrue(q.goalIsDefault());
        assertSame(Goal.IDLE, q.goal());
    }

    @Test
    public void theDefaultGoal() {
        TeleOpRig r = playing();
        assertSame(Goal.IDLE, r.step().goal());
        r.s.sup.heldCount = 2;
        assertSame(Goal.HOLD, r.step().goal());
        r.s.sup.heldCount = 0;
        r.s.sup.countKnown = false;
        assertSame("count unknown: HOLD", Goal.HOLD, r.step().goal());
        TeleOpRig m = new TeleOpRig(Bindings.OpMode.QB_MANUAL_TELEOP, new TestView()).play();
        assertSame(Goal.MANUAL, m.step().goal());
    }

    @Test
    public void everyReverseHold() {
        TeleOpRig r = playing();
        Requests q = r.hold(0, GamepadInputs.Y).step();
        assertTrue(q.jamIndexer);
        assertSame(Goal.EJECT_INDEXER, q.goal());
        q = r.releaseAll().hold(1, GamepadInputs.B).step();
        assertTrue("B on either pad", q.jamFlywheel);
        assertSame(Goal.EJECT_FLYWHEEL, q.goal());
        q = r.releaseAll().hold(0, GamepadInputs.A).step();
        assertTrue(q.reverseRoller);
        assertSame(Goal.EJECT_ROLLER, q.goal());
        q = r.releaseAll().hold(0, GamepadInputs.X).step();
        assertTrue(q.gentleReverse);
        assertSame(Goal.GENTLE_REVERSE, q.goal());
        assertTrue(q.fireHeld());
        q = r.releaseAll().hold(1, GamepadInputs.A).step();
        assertFalse("the intake jobs are gamepad 1 only", q.reverseRoller);
    }

    @Test
    public void jamBeatsScoreBeatsParkBeatsFlowerBeatsCollect() {
        TeleOpRig r = new TeleOpRig();
        r.hold(0, GamepadInputs.X).run(1.06); // AIM_ASSIST
        r.releaseAll().play().step();
        assertSame(TeleOpMode.AIM_ASSIST, r.intent().mode());
        Requests q = r.hold(0, GamepadInputs.RIGHT_BUMPER).rt(1.0).step();
        assertSame(Goal.SCORE, q.goal());
        q = r.hold(0, GamepadInputs.Y).step();
        assertSame(Goal.EJECT_INDEXER, q.goal());
        q = r.releaseAll().hold(0, GamepadInputs.DPAD_DOWN | GamepadInputs.RIGHT_BUMPER).step();
        assertSame(Goal.PARK, q.goal());
        assertSame(Requests.Source.ASSIST, q.goalSource());
    }

    @Test
    public void theRuleStopBeatsEverything() {
        TeleOpRig r = playing();
        r.in.match.phase = MatchInputs.Phase.STOPPED;
        Requests q = r.hold(0, GamepadInputs.Y).step();
        assertSame(Goal.IDLE, q.goal());
        assertSame(Requests.Source.RULE, q.goalSource());
        assertTrue(q.stopAsked());
        assertEquals(0.0, r.maxPower(), 0);
    }

    @Test
    public void initJobs() {
        TeleOpRig r = new TeleOpRig();
        Requests q = r.step();
        assertSame(Goal.IDLE, q.goal());
        assertEquals(Requests.NO_COUNT_ENTRY, q.countEntry);
        r.hold(0, GamepadInputs.DPAD_UP).step();
        r.releaseAll().step();
        r.hold(0, GamepadInputs.DPAD_UP).step();
        r.releaseAll().step();
        r.hold(0, GamepadInputs.DPAD_DOWN).step();
        q = r.releaseAll().step();
        assertEquals(1, q.countEntry);
        // no stick moves the robot in INIT
        r.sticks(1, 0, 0).step();
        assertEquals(0.0, r.maxPower(), 0);
    }

    @Test
    public void theInitConfirmNeedsAOneSecondHandsOffHold() {
        TeleOpRig r = new TeleOpRig();
        boolean confirmed = false;
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON).sticks(0.5, 0, 0);
        for (int i = 0; i < 80; i++) {
            confirmed |= r.step().initConfirm;
        }
        assertFalse("a stick pushed: not hands off", confirmed);
        r.releaseAll().step();
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON);
        int count = 0;
        for (int i = 0; i < 100; i++) {
            if (r.step().initConfirm) {
                count++;
                assertTrue(r.intent().initConfirmEvent());
            }
        }
        assertEquals("once per hold", 1, count);
    }

    @Test
    public void slowAndFieldFrame() {
        TeleOpRig r = playing();
        r.sticks(1, 0, 0).run(1.0);
        double full = r.maxPower();
        r.hold(0, GamepadInputs.LEFT_BUMPER).run(1.0);
        assertEquals(0.4, r.maxPower() / full, 0.02);
        assertTrue(r.intent().fieldCentric());
        r.releaseAll().hold(0, GamepadInputs.START).step();
        assertFalse(r.intent().fieldCentric());
        assertSame(Feedback.Cue.ROBOT_CENTRIC, r.prog.feedback().lastCue(0));
    }
}
