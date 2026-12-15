package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.junit.Test;

/** PORT-MAP.md 6.2 and 6.6 row 6: a push over 0.6 for 0.15 s takes over from an assist until its button is released. */
public class StickTakeoverTest {
    private static final double DT = 0.01;

    @Test
    public void aShortOrSoftPushDoesNotTakeOver() {
        TeleOpDriveMixer.HardPush p = new TeleOpDriveMixer.HardPush(new TuningShadow());
        for (int i = 0; i < 100; i++) {
            assertFalse(p.update(0.5, true, DT));
        }
        for (int i = 0; i < 10; i++) {
            assertFalse(p.update(0.9, true, DT));
        }
        assertFalse("a dip resets the timer", p.update(0.1, true, DT));
        for (int i = 0; i < 10; i++) {
            assertFalse(p.update(0.9, true, DT));
        }
    }

    @Test
    public void aHardPushTakesOverUntilTheButtonIsReleased() {
        TeleOpDriveMixer.HardPush p = new TeleOpDriveMixer.HardPush(new TuningShadow());
        boolean taken = false;
        for (int i = 0; i < 16 && !taken; i++) {
            taken = p.update(0.9, true, DT);
        }
        assertTrue(taken);
        assertTrue("the stick let go: still taken", p.update(0.0, true, DT));
        assertTrue(p.takenOver());
        assertFalse("released", p.update(0.0, false, DT));
        assertFalse(p.update(0.0, true, DT));
    }

    @Test
    public void noTakeoverWithoutAnAssistHeld() {
        TeleOpDriveMixer.HardPush p = new TeleOpDriveMixer.HardPush(new TuningShadow());
        for (int i = 0; i < 100; i++) {
            assertFalse(p.update(1.0, false, DT));
        }
        p.reset();
        assertFalse(p.takenOver());
    }
}
