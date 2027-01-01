package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.junit.Test;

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
    public void theShovelPlaceholderAndTheBenchWarning() {
        HealthReport r = new HealthReport();
        r.addShovelV2Placeholder();
        assertNull(r.addPullBenchWarning(true));
        r.addPullBenchWarning(false);
        assertEquals(1, r.count(HealthReport.Level.PLACEHOLDER));
        assertEquals(1, r.count(HealthReport.Level.WARNING));
        assertEquals(HealthReport.Level.WARNING, r.worst());
        assertTrue(r.get(0).fix.contains("PULL_BENCH_PASSED"));
        assertTrue(r.get(1).line().contains("[VERIFY SHOVEL-v2]"));
        assertTrue("placeholders and warnings never block START", r.startAllowed());
        r.missingDevice(HealthReport.Level.FATAL, "Turret encoder", "CH motor port 3");
        assertFalse(r.startAllowed());
        assertEquals(HealthReport.Level.FATAL, r.get(0).level);
    }

    @Test
    public void anUncalibratedShotAndAnUncheckedIndexerAreSaidBeforeTheMatch() {
        HealthReport r = new HealthReport();
        r.addConfigLines(new TuningShadow());
        boolean said = false;
        boolean direction = false;
        for (int i = 0; i < r.size(); i++) {
            said |= r.get(i).line().startsWith("Shot not calibrated: AUTO will not shoot");
            direction |= r.get(i).line().startsWith("Indexer direction not checked");
        }
        assertTrue(said);
        assertTrue(direction);
        assertTrue(r.startAllowed());
        assertNull(r.addShotCalibrationWarning(2));
    }

    /** A tuning root with every bench calibration measured. */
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
        }
    }

    @Test
    public void theBenchCalibrationsShowWhileTheyHoldTheirPlaceholders() {
        assertEquals("the shipped pass length", HealthReport.PLACEHOLDER_PASS_LEN_POLLEN_TICKS,
                QbTuning.Count.PASS_LEN_POLLEN_TICKS, 0.0);
        HealthReport r = new HealthReport();
        assertEquals(3, r.addBenchCalibrationPlaceholders(new TuningShadow()));
        assertEquals(3, r.count(HealthReport.Level.PLACEHOLDER));
        assertTrue(r.get(0).fix.contains("PASS_LEN"));
        assertTrue(r.get(1).fix.contains("FL-LOC-6"));
        assertTrue(r.startAllowed());
        HealthReport m = new HealthReport();
        assertEquals(0, m.addBenchCalibrationPlaceholders(new TuningShadow(
                Measured.class)));
        assertEquals(0, new HealthReport().addBenchCalibrationPlaceholders(null));
    }
}
