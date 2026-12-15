package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.io.GamepadOutputs;
import org.junit.Test;

/** PORT-MAP.md 6.7 rumble table: the pulses of each cue, one at a time, on the pads asked; sticky pulses are not cut. */
public class FeedbackTest {
    /** Runs the scheduler from {@code t0} for {@code s} at 10 ms and counts the pulses on {@code pad}. */
    private static int pulses(Feedback f, int pad, double t0, double s, int[] lengths) {
        GamepadOutputs out = new GamepadOutputs();
        int n = 0;
        for (double t = t0; t < t0 + s; t += 0.01) {
            f.update(t, out);
            if (out.rumbleMs[pad] > 0) {
                if (lengths != null && n < lengths.length) {
                    lengths[n] = out.rumbleMs[pad];
                }
                n++;
            }
        }
        return n;
    }

    @Test
    public void everyCueSendsItsPulsesInOrder() {
        for (Feedback.Cue c : Feedback.Cue.values()) {
            Feedback f = new Feedback();
            f.cue(c, Feedback.PAD1, 0.0);
            int[] lengths = new int[8];
            assertEquals(c.name(), c.pulseCount(), pulses(f, 0, 0.0, 3.0, lengths));
            for (int i = 0; i < c.pulseCount(); i++) {
                assertEquals(c.name(), c.pulse(i), lengths[i]);
            }
            assertEquals(0, f.pending(0));
        }
    }

    @Test
    public void theTableValues() {
        assertEquals(60, Feedback.Cue.STARTED.pulse(0));
        assertEquals(100, Feedback.Cue.ARRIVED.pulse(0));
        assertEquals(500, Feedback.Cue.FAULT.pulse(0));
        assertEquals(3, Feedback.Cue.NOT_ARRIVED.pulseCount());
        assertEquals(2, Feedback.Cue.PARK_NOW.pulseCount());
        assertEquals(300, Feedback.Cue.TAKEOVER.pulse(0));
        assertSame(Feedback.Cue.MODE_AUTO_SCORE, Feedback.modeCue(TeleOpMode.AUTO_SCORE));
        assertEquals(2, Feedback.modeCue(TeleOpMode.AIM_ASSIST).pulseCount());
        assertEquals(Feedback.LONG_MS, Feedback.modeCue(TeleOpMode.MANUAL).pulse(0));
        assertEquals(1, Feedback.Cue.FIELD_CENTRIC.pulseCount());
        assertEquals(2, Feedback.Cue.ROBOT_CENTRIC.pulseCount());
    }

    @Test
    public void padsAreSeparate() {
        Feedback f = new Feedback();
        f.cue(Feedback.Cue.PICK, Feedback.PAD2, 0.0);
        assertEquals(0, f.pending(0));
        assertEquals(1, f.pending(1));
        f.cue(Feedback.Cue.PARK_CANCELLED, Feedback.BOTH, 0.0);
        assertEquals(1, f.pending(0));
        assertSame(Feedback.Cue.PARK_CANCELLED, f.lastCue(1));
    }

    @Test
    public void aNewCueReplacesWaitingPulsesButNeverASticky() {
        Feedback f = new Feedback();
        f.cue(Feedback.Cue.NOT_ARRIVED, Feedback.PAD1, 0.0);
        f.cue(Feedback.Cue.STARTED, Feedback.PAD1, 0.0);
        assertEquals(1, f.pending(0));
        f.cue(Feedback.Cue.PARK_NOW, Feedback.PAD1, 0.0);
        f.cue(Feedback.Cue.FIRED, Feedback.PAD1, 0.0);
        assertEquals("the two PARK NOW pulses stay", 3, f.pending(0));
        int[] lengths = new int[4];
        assertEquals(3, pulses(f, 0, 0.0, 2.0, lengths));
        assertEquals(Feedback.SHORT_MS, lengths[0]);
        assertEquals(Feedback.SHORT_MS, lengths[1]);
        assertEquals(Feedback.BLIP_MS, lengths[2]);
    }

    @Test
    public void resetClearsEverything() {
        Feedback f = new Feedback();
        f.cue(Feedback.Cue.FAULT, Feedback.BOTH, 0.0);
        f.reset();
        assertEquals(0, f.pending(0));
        assertEquals(0, f.pending(1));
        assertEquals(null, f.lastCue(0));
    }
}
