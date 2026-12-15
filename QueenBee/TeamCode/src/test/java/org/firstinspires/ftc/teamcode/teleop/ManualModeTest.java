package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.junit.Test;

/** PORT-MAP.md 6.2 MANUAL (the QB Manual TeleOp, P7): preset fire, presets, lift hold, shovel by hand, no assists. */
public class ManualModeTest {
    private static TeleOpRig manual() {
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_MANUAL_TELEOP, new TestView()).play();
        r.step();
        return r;
    }

    @Test
    public void rtFiresThePreset() {
        TeleOpRig r = manual();
        assertFalse(r.step().fireAsked);
        Requests q = r.rt(1.0).step();
        assertTrue(q.fireAsked);
        assertSame(FireMode.MANUAL, q.fireMode);
        assertSame(Goal.SCORE, q.goal());
    }

    @Test
    public void presetPresses() {
        TeleOpRig r = manual();
        assertEquals(1, r.hold(0, GamepadInputs.DPAD_UP).step().presetStep);
        assertEquals("a press, not a hold", 0, r.step().presetStep);
        assertEquals(-1, r.releaseAll().hold(1, GamepadInputs.DPAD_DOWN).step().presetStep);
        assertTrue(r.releaseAll().hold(0, GamepadInputs.DPAD_LEFT).step().presetReset);
    }

    @Test
    public void liftHoldAndShovelByHand() {
        TeleOpRig r = manual();
        assertTrue(r.hold(0, GamepadInputs.DPAD_RIGHT).step().liftUpHold);
        assertFalse(r.releaseAll().step().liftUpHold);
        Requests q = r.lt(1.0).step();
        assertSame(Requests.ShovelAsk.MANUAL_HAND, q.shovel);
        assertTrue(q.sweepClearByDriver);
        assertSame(Goal.FLOWER, q.goal());
    }

    @Test
    public void noAssistsInManual() {
        TeleOpRig r = manual();
        r.lt(1.0).hold(0, GamepadInputs.DPAD_DOWN).sticks(0.5, 0, 0).run(0.5);
        assertSame(Assists.Kind.NONE, r.intent().assists().kind());
        assertSame(DriveOutputs.Source.STICKS, r.drive.source);
        assertTrue(r.maxPower() > 0);
    }

    @Test
    public void theFullTeleOpSwitchesToManualAndBack() {
        TeleOpRig r = new TeleOpRig().play();
        r.step();
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON).run(1.06);
        assertSame(TeleOpMode.MANUAL, r.intent().mode());
        assertSame(Goal.MANUAL, r.releaseAll().step().goal());
        assertSame(TeleOpMode.MANUAL, r.s.requests.mode);
    }
}
