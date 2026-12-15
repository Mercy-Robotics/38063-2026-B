package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

/**
 * TEST-PLAN.md 4.15 {@code ModePickerTest} (from {@code ModeSelectorTest}; PORT-MAP.md 6.3, decisions A3, P2, P3): a 1 s
 * hold in INIT picks the mode (default AUTO_SCORE), the rumble names it, and after PLAY the RS 1 s hold goes to MANUAL
 * and back to the INIT mode.
 */
public class ModePickerTest {
    @Test
    public void defaultIsAutoScoreAndManualTeleOpIsManualOnly() {
        assertEquals(TeleOpMode.AUTO_SCORE, new ModePicker(false).mode());
        ModePicker m = new ModePicker(true);
        assertEquals(TeleOpMode.MANUAL, m.mode());
        m.pickInInit(TeleOpMode.AIM_ASSIST);
        m.back();
        assertEquals(TeleOpMode.MANUAL, m.mode());
        assertFalse(m.takeChanged());
    }

    @Test
    public void oneSecondHoldsInInitPickTheMode() {
        TeleOpRig r = new TeleOpRig();
        r.hold(0, GamepadInputs.X).run(0.5);
        assertEquals("half a second is not a pick", TeleOpMode.AUTO_SCORE, r.intent().mode());
        r.run(0.52);
        assertEquals(TeleOpMode.AIM_ASSIST, r.intent().mode());
        assertEquals(Feedback.Cue.MODE_AIM_ASSIST, r.prog.feedback().lastCue(0));
        r.releaseAll().step();
        r.hold(0, GamepadInputs.LEFT_BUMPER).run(1.06);
        assertEquals(TeleOpMode.MANUAL, r.intent().mode());
        assertEquals(Feedback.Cue.MODE_MANUAL, r.prog.feedback().lastCue(0));
        r.releaseAll().step();
        r.hold(0, GamepadInputs.Y).run(1.06);
        assertEquals(TeleOpMode.AUTO_SCORE, r.intent().mode());
        assertEquals(TeleOpMode.AUTO_SCORE, r.s.requests.mode);
    }

    @Test
    public void theModeHoldTimeIsTunable() {
        TestView v = new TestView().set("TeleOp.MODE_HOLD_S", 0.5);
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_TELEOP, v);
        r.hold(0, GamepadInputs.X).run(0.52);
        assertEquals(TeleOpMode.AIM_ASSIST, r.intent().mode());
    }

    @Test
    public void rightStickHoldGoesToManualAndBackToTheInitMode() {
        TeleOpRig r = new TeleOpRig();
        r.hold(0, GamepadInputs.X).run(1.06);
        r.releaseAll().play().step();
        assertEquals(TeleOpMode.AIM_ASSIST, r.intent().mode());
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON).run(1.06);
        assertEquals(TeleOpMode.MANUAL, r.intent().mode());
        // still held: no flip back on the same hold
        r.run(1.0);
        assertEquals(TeleOpMode.MANUAL, r.intent().mode());
        r.releaseAll().step();
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON).run(1.06);
        assertEquals(TeleOpMode.AIM_ASSIST, r.intent().mode());
    }

    @Test
    public void backFromManualPickedInInitGoesToAutoScore() {
        ModePicker m = new ModePicker(false);
        m.pickInInit(TeleOpMode.MANUAL);
        assertTrue(m.takeChanged());
        m.back();
        assertEquals(TeleOpMode.AUTO_SCORE, m.mode());
        assertEquals(1, ModePicker.blips(TeleOpMode.AUTO_SCORE));
        assertEquals(2, ModePicker.blips(TeleOpMode.AIM_ASSIST));
        assertEquals(0, ModePicker.blips(TeleOpMode.MANUAL));
    }

    @Test
    public void manualTeleOpIgnoresModeHolds() {
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_MANUAL_TELEOP, new TestView());
        r.hold(0, GamepadInputs.Y).run(1.5);
        assertEquals(TeleOpMode.MANUAL, r.intent().mode());
        r.releaseAll().play().hold(0, GamepadInputs.RIGHT_STICK_BUTTON).run(1.5);
        assertEquals(TeleOpMode.MANUAL, r.intent().mode());
    }
}
