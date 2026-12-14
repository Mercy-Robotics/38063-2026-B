package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** TEST-PLAN.md 4.3 (structure, G22): each ARCHITECTURE.md 7.1 example lands in its level with its fix text, sorted. */
public class HealthReportTest {
    @Test
    public void theDesignExamplesLandInTheirLevelsWithTheirFixText() {
        HealthReport r = new HealthReport();
        assertNull(r.worst());
        r.placeholder("drive.wheelBase (LAYOUT)");
        r.missingDevice(HealthReport.Level.WARNING, "Webcam", "USB 2.0");
        r.missingDevice(HealthReport.Level.FATAL, "Pinpoint", "I2C 3");
        r.add(HealthReport.Level.WARNING, "Lift disabled", "DISABLE_LIFT is true");
        r.missingDevice(HealthReport.Level.FATAL, "Drive motors", "CH motor 0 to 3");

        assertEquals(5, r.size());
        assertEquals(2, r.count(HealthReport.Level.FATAL));
        assertEquals(2, r.count(HealthReport.Level.WARNING));
        assertEquals(1, r.count(HealthReport.Level.PLACEHOLDER));
        assertEquals(HealthReport.Level.FATAL, r.worst());
        assertTrue(r.hasFatal());

        assertEquals("Pinpoint not found: check I2C 3 cable and config name", r.get(0).line());
        assertEquals(HealthReport.Level.FATAL, r.get(1).level);
        assertEquals("Drive motors not found", r.get(1).what);
        assertEquals("Webcam not found", r.get(2).what);
        assertEquals("Lift disabled: DISABLE_LIFT is true", r.get(3).line());
        assertEquals(HealthReport.Level.PLACEHOLDER, r.get(4).level);
        assertEquals("drive.wheelBase (LAYOUT)", r.get(4).line());
    }

    @Test
    public void warningsAloneAreNotFatal() {
        HealthReport r = new HealthReport();
        r.missingDevice(HealthReport.Level.WARNING, "Front wall sensor", "I2C 2");
        assertFalse(r.hasFatal());
        assertEquals(HealthReport.Level.WARNING, r.worst());
    }
}
