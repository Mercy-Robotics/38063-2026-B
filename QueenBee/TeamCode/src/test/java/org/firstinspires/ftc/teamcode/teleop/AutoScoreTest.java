package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.15 {@code AutoScoreTest} (the TeleOp side; {@code FireGate} itself is SHOT's): in AUTO_SCORE the robot
 * asks to fire every loop in {@link FireMode#AUTO_SCORE}, so it fires only when the gate passes; HOLD FIRE (D-pad left)
 * vetoes; FLOWER, park, and eject holds also veto (their goals hold fire).
 */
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
        double[] axis = new double[2];
        Assists.flowerAxis(r.intent().alliance(), 0, axis);
        double[] n = new double[2];
        org.firstinspires.ftc.teamcode.drive.DockController.wallNormal(axis[0], axis[1], n);
        r.releaseAll().pose(axis[0] - n[0] * 0.6, axis[1] - n[1] * 0.6, Math.atan2(n[1], n[0]));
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
