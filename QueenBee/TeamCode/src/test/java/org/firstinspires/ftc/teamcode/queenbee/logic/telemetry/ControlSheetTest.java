package org.firstinspires.ftc.teamcode.queenbee.logic.telemetry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.HashSet;
import java.util.Set;

import org.firstinspires.ftc.teamcode.queenbee.config.Controls;
import org.junit.Test;

/** Kinetic controller labels: one map per OpMode, built from Controls, no control labeled twice in the same phase. */
public class ControlSheetTest {
    @Test
    public void mapsFollowControlsAndHaveNoDuplicates() {
        assertEquals(2, ControlSheet.all().size());
        for (ControlSheet.Sheet s : ControlSheet.all()) {
            assertFalse(s.rows.isEmpty());
            Set<String> seen = new HashSet<>();
            for (ControlSheet.Row r : s.rows) {
                String phase = r.pad == ControlSheet.Pad.INIT ? "init" : "play";
                assertTrue(s.opMode + " " + r.control, seen.add(phase + ":" + r.control));
                assertEquals(r.control.toLowerCase(), r.control);
            }
        }
        boolean intake = false;
        for (ControlSheet.Row r : ControlSheet.all().get(0).rows) {
            intake |= r.control.equals(ControlSheet.id(Controls.INTAKE_BUTTON)) && r.pad == ControlSheet.Pad.EITHER;
        }
        assertTrue(intake);
    }
}
