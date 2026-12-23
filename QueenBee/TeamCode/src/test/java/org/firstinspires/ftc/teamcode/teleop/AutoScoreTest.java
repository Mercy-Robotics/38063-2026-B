package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

public class AutoScoreTest {
    private static TeleOpRig playing() {
        TeleOpRig r = new TeleOpRig().play();
        r.step();
        return r;
    }

    @Test
    public void autoScoreAsksToFireEveryLoop() {
        TeleOpRig r = playing();
        for (int i = 0; i < 10; i++) {
            Requests q = r.step();
            assertTrue(q.fireAsked);
            assertSame(FireMode.AUTO_SCORE, q.fireMode);
            assertFalse(q.fireHeld());
        }
    }

    @Test
    public void noFireRequestInInit() {
        TeleOpRig r = new TeleOpRig();
        assertFalse(r.step().fireAsked);
    }

    @Test
    public void holdFireVetoes() {
        TeleOpRig r = playing();
        Requests q = r.hold(0, GamepadInputs.DPAD_LEFT).step();
        assertTrue(q.holdFire);
        assertTrue(q.fireHeld());
    }

    @Test
    public void flowerParkAndEjectHoldsVeto() {
        TeleOpRig r = playing();
        assertTrue(r.hold(0, GamepadInputs.DPAD_DOWN).step().fireHeld());
        assertTrue(r.releaseAll().hold(0, GamepadInputs.Y).step().fireHeld());
        assertTrue(r.releaseAll().hold(0, GamepadInputs.B).step().fireHeld());
        // LT at a FLOWER: the pull's goal holds fire
        r.releaseAll();
        AssistsTest.atFlower(r, 0, 0.6);
        Requests q = r.lt(1.0).step();
        assertSame(Goal.FLOWER, q.goal());
        assertTrue(q.fireHeld());
    }

    @Test
    public void rtInAutoScoreIsTheScoreSpotAssist() {
        TeleOpRig r = playing();
        Requests q = r.rt(1.0).step();
        assertSame(Goal.SCORE, q.goal());
        assertSame(Requests.Source.ASSIST, q.goalSource());
        assertTrue(q.fireAsked);
    }
}
