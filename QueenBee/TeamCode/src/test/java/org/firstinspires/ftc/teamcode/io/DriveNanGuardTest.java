package org.firstinspires.ftc.teamcode.io;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * TEST-PLAN.md 4.7 (2026-12-14, LOCALIZATION.md 6.6.3, AUTO-SPIN C5): a NaN or infinite power from the Pedro shim or any
 * assist is written as 0 with one DRIVE_NAN event, latched once per OpMode with its source.
 */
public class DriveNanGuardTest {
    @Test
    public void nanAndInfinityBecomeZeroAndLatchOnceWithTheSource() {
        DriveOutputs d = new DriveOutputs();
        d.setAll(0.4, 0.4, 0.4, 0.4, DriveOutputs.Source.STICKS);
        d.setAll(0.5, Double.NaN, 0.5, 0.5, DriveOutputs.Source.PEDRO);
        assertEquals(0.0, d.power(DriveOutputs.BL), 0.0);
        assertEquals(0.5, d.power(DriveOutputs.FL), 0.0);
        assertTrue(d.nanLatched());
        assertEquals(DriveOutputs.Source.PEDRO, d.nanSource());
        assertTrue("one event", d.takeNanEvent());
        assertFalse(d.takeNanEvent());

        d.set(DriveOutputs.FR, Double.POSITIVE_INFINITY, DriveOutputs.Source.ASSIST);
        d.set(DriveOutputs.BR, Double.NEGATIVE_INFINITY, DriveOutputs.Source.ASSIST);
        assertEquals(0.0, d.power(DriveOutputs.FR), 0.0);
        assertEquals(0.0, d.power(DriveOutputs.BR), 0.0);
        assertEquals("the first source stays", DriveOutputs.Source.PEDRO, d.nanSource());
        assertFalse("latched once per OpMode", d.takeNanEvent());
        assertEquals(3, d.nanCount());

        d.resetOpMode();
        assertFalse(d.nanLatched());
        assertTrue(d.isZero());
        d.set(DriveOutputs.FL, Double.NaN, DriveOutputs.Source.ASSIST);
        assertTrue(d.takeNanEvent());
        assertEquals(DriveOutputs.Source.ASSIST, d.nanSource());
    }

    @Test
    public void finitePowersPassUnchanged() {
        DriveOutputs d = new DriveOutputs();
        d.setAll(-1.0, -0.25, 0.25, 1.0, DriveOutputs.Source.PEDRO);
        assertEquals(-1.0, d.power(DriveOutputs.FL), 0.0);
        assertEquals(-0.25, d.power(DriveOutputs.BL), 0.0);
        assertEquals(0.25, d.power(DriveOutputs.FR), 0.0);
        assertEquals(1.0, d.power(DriveOutputs.BR), 0.0);
        assertFalse(d.nanLatched());
        assertEquals(DriveOutputs.Source.PEDRO, d.source);
    }
}
