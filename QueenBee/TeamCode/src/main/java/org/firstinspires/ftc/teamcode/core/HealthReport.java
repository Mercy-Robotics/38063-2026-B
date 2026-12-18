package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

import java.util.ArrayList;
import java.util.List;

/**
 * Build findings sorted by level (ARCHITECTURE.md 7.1): FATAL, WARNING, PLACEHOLDER, each with the device or value it
 * names and the fix text the Driver Station shows. M1 builds the structure that {@code HardwareParts} fills (a missing
 * device builds a no-op IO and a finding; INIT never throws); the INIT report and the Driver Station lines are M5
 * (G22). Built in INIT only, so it may allocate.
 */
public final class HealthReport {
    /** Finding levels, most severe first. */
    public enum Level { FATAL, WARNING, PLACEHOLDER }

    /** One finding. */
    public static final class Finding {
        public final Level level;
        public final String what;
        public final String fix;
        private final String line;

        Finding(Level level, String what, String fix) {
            this.level = level;
            this.what = what;
            this.fix = fix;
            this.line = fix.isEmpty() ? what : what + ": " + fix;
        }

        /** The Driver Station line: what, then the fix (built once). */
        public String line() {
            return line;
        }
    }

    private final List<Finding> findings = new ArrayList<>();

    /** Adds a finding; the list stays sorted by level (insertion order within a level). */
    public Finding add(Level level, String what, String fix) {
        Finding f = new Finding(level, what, fix == null ? "" : fix);
        int at = findings.size();
        for (int i = 0; i < findings.size(); i++) {
            if (findings.get(i).level.ordinal() > level.ordinal()) {
                at = i;
                break;
            }
        }
        findings.add(at, f);
        return f;
    }

    /**
     * A missing device: "Pinpoint not found: check I2C 3 cable and config name" (ARCHITECTURE.md 7.1). {@code where} is
     * the port as people say it ("I2C 3", "EH motor 1").
     */
    public Finding missingDevice(Level level, String device, String where) {
        return add(level, device + " not found", "check " + where + " cable and config name");
    }

    /** A config value still LAYOUT, CHANGING, VERIFY, or WAIT: counted only; Robot Check lists them. */
    public Finding placeholder(String value) {
        return add(Level.PLACEHOLDER, value, "");
    }

    public int size() {
        return findings.size();
    }

    /** Finding {@code i} in sorted order (FATAL first). */
    public Finding get(int i) {
        return findings.get(i);
    }

    public int count(Level level) {
        int n = 0;
        for (Finding f : findings) {
            if (f.level == level) {
                n++;
            }
        }
        return n;
    }

    /** The most severe level present, or null when there is no finding. */
    public Level worst() {
        return findings.isEmpty() ? null : findings.get(0).level;
    }

    /** A FATAL finding means drive-only safe mode (ARCHITECTURE.md 7.1). */
    public boolean hasFatal() {
        return count(Level.FATAL) > 0;
    }

    /** START is refused while a FATAL finding stands (M5-PLAN.md 4.1; the OpMode shell asks this). */
    public boolean startAllowed() {
        return !hasFatal();
    }

    /** The {@code DISABLE_} pit switches (ARCHITECTURE.md 7.1): each one that is on is a WARNING with its fix. */
    private static final String[] PIT_SWITCHES = {
            "DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_FORCED_PARK", "DISABLE_INTAKE",
            "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"};

    /** How many pit switches there are. */
    public static int pitSwitchCount() {
        return PIT_SWITCHES.length;
    }

    /** Pit switch {@code i}'s name (without the {@code Pit.} prefix). */
    public static String pitSwitch(int i) {
        return PIT_SWITCHES[i];
    }

    /** What each pit switch turns off, in {@link #PIT_SWITCHES} order. */
    private static final String[] PIT_WHAT = {
            "Lift disabled", "Shovel disabled (limp at STOW, every FLOWER pull refused)", "Webcam disabled",
            "Forced park disabled", "Intake disabled", "Indexer disabled", "Shooter disabled", "Turret disabled",
            "Hood disabled"};

    /**
     * Adds one WARNING per pit switch that is on in {@code view} (read through the view, {@code Pit.*}): "Lift disabled:
     * DISABLE_LIFT is true; set it false in QbTuning.Pit before a match". Returns how many were on.
     */
    public int addPitSwitches(TuningView view) {
        int n = 0;
        for (int i = 0; i < PIT_SWITCHES.length; i++) {
            int slot = view == null ? -1 : view.slotOf("Pit." + PIT_SWITCHES[i], 0);
            if (slot >= 0 && view.getBoolean(slot)) {
                add(Level.WARNING, PIT_WHAT[i], PIT_SWITCHES[i] + " is true; set it false in QbTuning.Pit before a match");
                n++;
            }
        }
        return n;
    }

    /** The shovel v2 line (M5-PLAN.md G31): every shovel value is provisional until the spec is approved. */
    public Finding addShovelV2Placeholder() {
        return add(Level.PLACEHOLDER, "Shovel v2 values provisional",
                "SHOVEL-SPEC-v2 is not approved; every QbTuning.Shovel value is [VERIFY SHOVEL-v2]");
    }

    /** The field line (M5-PLAN.md G31): the game-manual field values still to measure ({@code docs/FIELD-MEASURE.md}). */
    public Finding addFieldMeasurePlaceholder() {
        return add(Level.PLACEHOLDER, FieldConfig.UNMEASURED_COUNT + " field values not measured",
                "measure them on the practice field (docs/FIELD-MEASURE.md)");
    }

    /** The shipped placeholders of the bench calibrations the sim cannot check (QbTuning, [MEASURE]). */
    public static final double PLACEHOLDER_PASS_LEN_POLLEN_TICKS = 43.0;
    public static final double PLACEHOLDER_PASS_LEN_NECTAR_TICKS = 55.0;
    public static final double PLACEHOLDER_LASER_GAIN_MM_PER_V = 303.0303;
    public static final double PLACEHOLDER_SHOVEL_STOW_SERVO_POS = 0.95;
    public static final int PLACEHOLDER_SHOVEL_SERVO_SIGN = -1;
    public static final double PLACEHOLDER_SHOVEL_SERVO_DEG_PER_UNIT = 355.0;

    /**
     * One PLACEHOLDER line per bench calibration that still holds its shipped placeholder in {@code view} (the sim plants
     * use their own values, so no sim run can say whether these are right): the S1 pass lengths
     * ({@code Count.PASS_LEN_*_TICKS}: too short a length counts every ball as two), the analog wall lasers' gain
     * ({@code Loc.WALL_GAIN}, FL-LOC-6 and FL-08: the wall-beam robot evidence stays off until it is measured), and the
     * shovel servo map ({@code Shovel.STOW_SERVO_POS}, {@code SERVO_SIGN}, {@code SERVO_DEG_PER_UNIT}). Returns how
     * many were added.
     */
    public int addBenchCalibrationPlaceholders(TuningView view) {
        int n = 0;
        if (is(view, "Count.PASS_LEN_POLLEN_TICKS", 0, PLACEHOLDER_PASS_LEN_POLLEN_TICKS)
                || is(view, "Count.PASS_LEN_NECTAR_TICKS", 0, PLACEHOLDER_PASS_LEN_NECTAR_TICKS)) {
            add(Level.PLACEHOLDER, "S1 pass length not measured",
                    "measure one POLLEN and one NECTAR pass on the bench, then set Count.PASS_LEN_*_TICKS");
            n++;
        }
        if (is(view, "Loc.WALL_GAIN", 1, PLACEHOLDER_LASER_GAIN_MM_PER_V)
                || is(view, "Loc.WALL_GAIN", 2, PLACEHOLDER_LASER_GAIN_MM_PER_V)
                || is(view, "Loc.WALL_GAIN", 3, PLACEHOLDER_LASER_GAIN_MM_PER_V)) {
            add(Level.PLACEHOLDER, "Wall laser gain not measured",
                    "run FL-LOC-6 and FL-08, then set Loc.WALL_GAIN (wall-beam robot evidence stays off until then)");
            n++;
        }
        if (is(view, "Shovel.STOW_SERVO_POS", 0, PLACEHOLDER_SHOVEL_STOW_SERVO_POS)
                && isInt(view, "Shovel.SERVO_SIGN", PLACEHOLDER_SHOVEL_SERVO_SIGN)
                && is(view, "Shovel.SERVO_DEG_PER_UNIT", 0, PLACEHOLDER_SHOVEL_SERVO_DEG_PER_UNIT)) {
            add(Level.PLACEHOLDER, "Shovel servo map not measured",
                    "measure the stow position, sign, and degrees per unit on the bench (QbTuning.Shovel)");
            n++;
        }
        return n;
    }

    private static boolean is(TuningView view, String name, int element, double placeholder) {
        int slot = view == null ? -1 : view.slotOf(name, element);
        return slot >= 0 && view.getDouble(slot) == placeholder;
    }

    private static boolean isInt(TuningView view, String name, int placeholder) {
        int slot = view == null ? -1 : view.slotOf(name, 0);
        return slot >= 0 && view.getInt(slot) == placeholder;
    }

    /** G35: the shovel bench test is not recorded: a WARNING in practice (a match build refuses the pull). */
    public Finding addPullBenchWarning(boolean benchPassed) {
        return benchPassed ? null : add(Level.WARNING, "Shovel bench test not recorded",
                "run the F1 drop-load bench test, then set Shovel.PULL_BENCH_PASSED");
    }
}
