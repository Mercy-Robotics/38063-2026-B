package org.firstinspires.ftc.teamcode.queenbee.logic.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ModeSelectorTest {
    @Test
    public void modesSwitchAndManualReturnsToThePreviousMode() {
        ModeSelector m = new ModeSelector();
        assertEquals(Mode.POLLEN, m.mode());
        m.update(false, true, false, false);
        assertEquals(Mode.NECTAR, m.mode());
        assertTrue(m.takeChanged());
        assertFalse(m.takeChanged());
        m.update(false, false, false, true);
        assertEquals(Mode.MANUAL, m.mode());
        m.update(true, false, false, false);  // D-pad left is a MANUAL control here
        assertEquals(Mode.MANUAL, m.mode());
        m.update(false, false, false, true);
        assertEquals(Mode.NECTAR, m.mode());
        m.update(false, false, true, false);
        assertEquals(Mode.FLOWER, m.mode());
        m.update(false, false, true, false);
        assertEquals(Mode.POLLEN, m.mode());
    }
}
