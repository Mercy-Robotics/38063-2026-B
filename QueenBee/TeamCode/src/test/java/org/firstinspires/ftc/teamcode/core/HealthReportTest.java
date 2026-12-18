package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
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

    /** A view where only the named pit switches read true. */
    private static TuningView pitView(String... on) {
        return new TuningView() {
            @Override
            public int slotOf(String name, int element) {
                for (int i = 0; i < HealthReport.pitSwitchCount(); i++) {
                    if (name.equals("Pit." + HealthReport.pitSwitch(i))) {
                        return i;
                    }
                }
                return -1;
            }

            @Override
            public double getDouble(int slot) {
                for (String s : on) {
                    if (s.equals(HealthReport.pitSwitch(slot))) {
                        return Double.longBitsToDouble(1L);
                    }
                }
                return 0.0;
            }
        };
    }

    @Test
    public void everyPitSwitchIsAQbTuningBoolean() {
        TuningShadow shadow = new TuningShadow(QbTuning.class);
        for (int i = 0; i < HealthReport.pitSwitchCount(); i++) {
            assertTrue(HealthReport.pitSwitch(i), shadow.slotOf("Pit." + HealthReport.pitSwitch(i), 0) >= 0);
        }
        HealthReport r = new HealthReport();
        assertEquals("the shipped switches are all off", 0, r.addPitSwitches(shadow));
        assertEquals(0, r.size());
    }

    @Test
    public void anOnPitSwitchIsAWarningWithItsFix() {
        HealthReport r = new HealthReport();
        assertEquals(2, r.addPitSwitches(pitView("DISABLE_SHOVEL", "DISABLE_LIFT")));
        assertEquals(2, r.count(HealthReport.Level.WARNING));
        assertTrue(r.get(0).fix.startsWith("DISABLE_"));
        assertTrue(r.get(0).fix.contains("QbTuning.Pit"));
        assertTrue(r.startAllowed());
        assertEquals(0, new HealthReport().addPitSwitches(null));
    }

    @Test
    public void theShovelAndFieldPlaceholdersAndTheBenchWarning() {
        HealthReport r = new HealthReport();
        r.addShovelV2Placeholder();
        r.addFieldMeasurePlaceholder();
        assertNull(r.addPullBenchWarning(true));
        r.addPullBenchWarning(false);
        assertEquals(2, r.count(HealthReport.Level.PLACEHOLDER));
        assertEquals(1, r.count(HealthReport.Level.WARNING));
        assertEquals(HealthReport.Level.WARNING, r.worst());
        assertTrue(r.get(0).fix.contains("PULL_BENCH_PASSED"));
        boolean shovel = false;
        boolean field = false;
        for (int i = 0; i < r.size(); i++) {
            shovel |= r.get(i).line().contains("[VERIFY SHOVEL-v2]");
            field |= r.get(i).what.startsWith(FieldConfig.UNMEASURED_COUNT + " field values");
        }
        assertTrue(shovel);
        assertTrue(field);
        assertTrue("placeholders and warnings never block START", r.startAllowed());
        r.missingDevice(HealthReport.Level.FATAL, "Turret encoder", "CH motor port 3");
        assertFalse(r.startAllowed());
        assertEquals(HealthReport.Level.FATAL, r.get(0).level);
    }

    /** Bench calibrations measured (a tuning root of its own: none holds its shipped placeholder). */
    public static final class Measured {
        public static final class Count {
            public static double PASS_LEN_POLLEN_TICKS = 98.0;
            public static double PASS_LEN_NECTAR_TICKS = 121.0;
        }

        public static final class Loc {
            public static double[] WALL_GAIN = {1.0, 1000.0, 1000.0, 1000.0};
        }

        public static final class Shovel {
            public static double STOW_SERVO_POS = 0.93;
            public static int SERVO_SIGN = -1;
            public static double SERVO_DEG_PER_UNIT = 355.0;
        }
    }

    @Test
    public void theBenchCalibrationsShowWhileTheyHoldTheirPlaceholders() {
        // the shipped tuning: the S1 pass lengths, the laser gain, and the shovel servo map are placeholders
        assertEquals("the shipped pass length", HealthReport.PLACEHOLDER_PASS_LEN_POLLEN_TICKS,
                org.firstinspires.ftc.teamcode.config.QbTuning.Count.PASS_LEN_POLLEN_TICKS, 0.0);
        HealthReport r = new HealthReport();
        assertEquals(3, r.addBenchCalibrationPlaceholders(new org.firstinspires.ftc.teamcode.config.TuningShadow()));
        assertEquals(3, r.count(HealthReport.Level.PLACEHOLDER));
        assertTrue(r.get(0).fix.contains("PASS_LEN"));
        assertTrue(r.get(1).fix.contains("FL-LOC-6"));
        assertTrue(r.startAllowed());
        // measured: no line
        HealthReport m = new HealthReport();
        assertEquals(0, m.addBenchCalibrationPlaceholders(new org.firstinspires.ftc.teamcode.config.TuningShadow(
                Measured.class)));
        assertEquals(0, new HealthReport().addBenchCalibrationPlaceholders(null));
    }
}
