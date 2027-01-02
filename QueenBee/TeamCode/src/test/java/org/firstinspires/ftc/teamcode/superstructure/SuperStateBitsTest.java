package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import org.junit.Test;

/** Two branches that add a flag can take the same bit, and Git joins them silently. */
public class SuperStateBitsTest {
    private static void assertBitsDiffer(String prefix) throws Exception {
        int seen = 0;
        int flags = 0;
        for (Field f : SuperState.class.getFields()) {
            if (!f.getName().startsWith(prefix)) {
                continue;
            }
            int bit = f.getInt(null);
            assertEquals(f.getName() + " is one bit", 1, Integer.bitCount(bit));
            assertEquals(f.getName() + " takes a bit that is used", 0, seen & bit);
            seen |= bit;
            flags++;
        }
        assertTrue(flags > 1);
    }

    @Test
    public void everyLedBitIsItsOwn() throws Exception {
        assertBitsDiffer("LED_");
    }

    @Test
    public void everyRumbleBitIsItsOwn() throws Exception {
        assertBitsDiffer("RUMBLE_");
    }
}
