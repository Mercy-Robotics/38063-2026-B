package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.junit.Test;

/** PORT-MAP.md 6.2.6: gamepad 2 LB and RB step the target; it clears after 10 s unused or when its action ends. */
public class TargetPickerTest {
    @Test
    public void nextAndPreviousWrap() {
        TargetPicker p = new TargetPicker();
        p.next(0);
        assertSame(TargetPicker.Target.SCORE_SPOT_1, p.pick());
        p.previous(0);
        p.previous(0);
        assertSame(TargetPicker.Target.PARK_MID, p.pick());
        assertTrue(p.takeChanged());
        assertFalse(p.takeChanged());
        assertEquals(TargetPicker.Target.PARK_MID.ordinal(), p.pickIndex());
        assertSame(TargetPicker.Target.PARK_MID, TargetPicker.Target.of(p.pickIndex()));
    }

    @Test
    public void clearsAfterTheClearTimeUnused() {
        TargetPicker p = new TargetPicker(new TestView().set("Assist.PICK_CLEAR_S", 4.0));
        p.next(1.0);
        p.update(null, 4.9);
        assertSame(TargetPicker.Target.SCORE_SPOT_1, p.pick());
        p.update(null, 5.0);
        assertNull(p.pick());
        assertEquals(-1, p.pickIndex());
    }

    @Test
    public void clearsWhenItsActionEnds() {
        TargetPicker p = new TargetPicker();
        p.previous(0.0); // PARK_HIGH
        assertSame(TargetPicker.Target.PARK_HIGH, p.pickFor(TargetPicker.Kind.PARK));
        assertNull(p.pickFor(TargetPicker.Kind.SCORE));
        p.update(TargetPicker.Kind.PARK, 1.0);
        p.update(TargetPicker.Kind.PARK, 30.0);
        assertSame("in use: no timeout", TargetPicker.Target.PARK_HIGH, p.pick());
        p.update(null, 30.02);
        assertNull(p.pick());
    }

    @Test
    public void gamepadTwoBumpersPickAndTheRequestCarriesIt() {
        TeleOpRig r = new TeleOpRig().play();
        r.step();
        r.hold(1, GamepadInputs.RIGHT_BUMPER).step();
        assertEquals(TargetPicker.Target.SCORE_SPOT_1.ordinal(), r.s.requests.targetPick);
        assertEquals(Feedback.Cue.PICK, r.prog.feedback().lastCue(1));
        r.releaseAll().step();
        r.hold(1, GamepadInputs.LEFT_BUMPER).step();
        assertEquals(TargetPicker.Target.PARK_HIGH.ordinal(), r.s.requests.targetPick);
    }
}
