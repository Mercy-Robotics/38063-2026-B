package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/** TEST-PLAN.md 4.15 {@code AimAssistTest}: fires only while RT is held (the hard gates are SHOT's), HOLD FIRE vetoes. */
public class AimAssistTest {
    private static TeleOpRig aimAssist() {
        TeleOpRig r = new TeleOpRig();
        r.hold(0, GamepadInputs.X).run(1.06);
        r.releaseAll().play().step();
        return r;
    }

    @Test
    public void firesOnlyWhileRtIsHeld() {
        TeleOpRig r = aimAssist();
        assertSame(TeleOpMode.AIM_ASSIST, r.intent().mode());
        Requests q = r.step();
        assertFalse(q.fireAsked);
        q = r.rt(1.0).step();
        assertTrue(q.fireAsked);
        assertSame(FireMode.AIM_ASSIST, q.fireMode);
        assertSame(Goal.SCORE, q.goal());
        assertSame(Requests.Source.DRIVER, q.goalSource());
        q = r.rt(0.0).step();
        assertFalse(q.fireAsked);
    }

    @Test
    public void aLightTriggerTouchIsNotAPress() {
        TeleOpRig r = aimAssist();
        assertFalse(r.rt(0.2).step().fireAsked);
    }

    @Test
    public void holdFireVetoesRt() {
        TeleOpRig r = aimAssist();
        Requests q = r.rt(1.0).hold(0, GamepadInputs.DPAD_LEFT).step();
        assertTrue(q.fireHeld());
    }

    @Test
    public void handShotOnDpadUp() {
        TeleOpRig r = aimAssist();
        Requests q = r.hold(1, GamepadInputs.DPAD_UP).step();
        assertTrue(q.fireAsked);
        assertSame(FireMode.HAND_SHOT, q.fireMode);
        assertSame(Goal.SCORE, q.goal());
    }

    @Test
    public void rtDrivesNoAssistInAimAssist() {
        TeleOpRig r = aimAssist();
        r.rt(1.0).run(0.5);
        assertSame(Assists.Kind.NONE, r.intent().assists().kind());
    }
}
