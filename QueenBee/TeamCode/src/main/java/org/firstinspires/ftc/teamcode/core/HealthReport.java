package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.shot.ShotParams;

import java.util.ArrayList;
import java.util.List;

/** Build findings sorted by level, each with the fix text the Driver Station shows. INIT only (allocates). */
public final class HealthReport {
    /** Most severe first. */
    public enum Level { FATAL, WARNING, PLACEHOLDER }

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

        public String line() {
            return line;
        }
    }

    private final List<Finding> findings = new ArrayList<>();

    /** Keeps the list sorted by level, then those with a fix text first, then by insertion order. */
    public Finding add(Level level, String what, String fix) {
        Finding f = new Finding(level, what, fix == null ? "" : fix);
        int at = findings.size();
        for (int i = 0; i < findings.size(); i++) {
            if (rank(findings.get(i)) > rank(f)) {
                at = i;
                break;
            }
        }
        findings.add(at, f);
        return f;
    }

    private static int rank(Finding f) {
        return 2 * f.level.ordinal() + (f.fix.isEmpty() ? 1 : 0);
    }

    /** Findings the INIT screen shows: every FATAL and WARNING, filled up with placeholders to this many. */
    public static final int INIT_LINES = 8;

    /** The INIT screen's lines, the most important first, then how many are left out. */
    public void initLines(StringBuilder sb) {
        int shown = Math.min(size(), Math.max(INIT_LINES, count(Level.FATAL) + count(Level.WARNING)));
        for (int i = 0; i < shown; i++) {
            sb.append(get(i).line()).append('\n');
        }
        if (shown < size()) {
            sb.append("and ").append(size() - shown).append(" more to measure (docs/ROBOT-TESTS.md)\n");
        }
    }

    /** {@code where} is the port as people say it ("I2C 3", "EH motor 1"). */
    public Finding missingDevice(Level level, String device, String where) {
        return add(level, device + " not found", "check " + where + " cable and config name");
    }

    public Finding placeholder(String value) {
        return add(Level.PLACEHOLDER, value, "");
    }

    public int size() {
        return findings.size();
    }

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

    /** The most severe level present, or null. */
    public Level worst() {
        return findings.isEmpty() ? null : findings.get(0).level;
    }

    public boolean hasFatal() {
        return count(Level.FATAL) > 0;
    }

    public boolean startAllowed() {
        return !hasFatal();
    }

    private static final String[] PIT_SWITCHES = {
            "DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_FORCED_PARK", "DISABLE_INTAKE",
            "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"};

    public static int pitSwitchCount() {
        return PIT_SWITCHES.length;
    }

    public static String pitSwitch(int i) {
        return PIT_SWITCHES[i];
    }

    /** What each switch turns off, in {@link #PIT_SWITCHES} order. */
    private static final String[] PIT_WHAT = {
            "Lift disabled", "Shovel disabled (limp at STOW, every FLOWER pull refused)", "Webcam disabled",
            "Forced park disabled", "Intake disabled", "Indexer disabled", "Shooter disabled", "Turret disabled",
            "Hood disabled"};

    /** Adds one WARNING per pit switch that is on; returns how many were on. */
    public int addPitSwitches(TuningView view) {
        int n = 0;
        for (int i = 0; i < PIT_SWITCHES.length; i++) {
            int slot = view == null ? -1 : view.slotOf("Pit." + PIT_SWITCHES[i], 0);
            if (slot >= 0 && view.getBoolean(slot)) {
                add(Level.WARNING, PIT_WHAT[i],
                        PIT_SWITCHES[i] + " is true; set it false in QbTuning.Pit before a match");
                n++;
            }
        }
        return n;
    }

    public Finding addShovelV2Placeholder() {
        return add(Level.PLACEHOLDER, "Shovel angles not checked on the robot",
                "check STOW, GATE, INSERT, and DRAIN on the robot [VERIFY SHOVEL-v2]");
    }

    /** The shipped placeholders of the bench calibrations. */
    public static final double PLACEHOLDER_PASS_LEN_POLLEN_TICKS = 43.0;
    public static final double PLACEHOLDER_PASS_LEN_NECTAR_TICKS = 55.0;
    public static final double PLACEHOLDER_LASER_GAIN_MM_PER_V = 303.0303;
    public static final double PLACEHOLDER_SHOVEL_STOW_SERVO_POS = 0.95;
    private static final double HOOD_HIGH_STOP_PLACEHOLDER = 0.30
            + QbConfig.Hood.RATIO * (QbConfig.Hood.STOP_HIGH_RAD - QbConfig.Hood.STOP_LOW_RAD) / Math.toRadians(355.0);

    /**
     * Adds a line per bench calibration that still holds its placeholder; returns how many. The sim plants use their
     * own values, so no sim run can catch these.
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
                    "do step 14 of docs/ROBOT-TESTS.md, then set Loc.WALL_GAIN");
            n++;
        }
        if (is(view, "Shovel.STOW_SERVO_POS", 0, PLACEHOLDER_SHOVEL_STOW_SERVO_POS)) {
            add(Level.WARNING, "Shovel servo map not measured: shovel stays off",
                    "measure the stow position, sign, and degrees per unit on the bench (QbTuning.Shovel)");
            n++;
        }
        return n;
    }

    /**
     * Adds a line per mechanism whose tunables still hold what ships, naming them; returns how many. A WARNING where
     * the mechanism then stays off or can reach a hard stop. Nothing here blocks START.
     */
    public int addUnsetTunables(TuningView view) {
        return unset(view, Level.WARNING, "Hood servo not measured: it may push on a stop",
                        "Hood.SERVO_AT_LOW_STOP", 0.30, "Hood.SERVO_AT_HIGH_STOP", HOOD_HIGH_STOP_PLACEHOLDER)
                + unset(view, Level.WARNING, "Hood feedback not measured: only preset shots fire",
                        "Hood.FB_V_AT_MIN", 0.0, "Hood.FB_V_AT_MAX", 0.0)
                + unset(view, Level.PLACEHOLDER, "Flywheel gains not tuned", "Shooter.KS", 0.0, "Shooter.KP", 0.0)
                + unset(view, Level.PLACEHOLDER, "Turret speed not measured: slower than needed near the stops",
                        "Turret.FREE_DEG_PER_S", 507.0)
                + unset(view, Level.PLACEHOLDER, "Escapement not measured", "Escapement.OPEN_STOP_SERVO_POS", 0.5)
                + unset(view, Level.PLACEHOLDER, "Shovel feedback not measured", "Shovel.FB_V_AT_STOW", 0.0,
                        "Shovel.FB_V_AT_INSERT", 0.0)
                + unset(view, Level.PLACEHOLDER, "Shot aim not fitted", "Shot.ETA0_POLLEN", 0.758,
                        "Shot.ETA0_NECTAR", 0.730, "Shot.DALPHA_POLLEN_DEG", 0.0, "Shot.DALPHA_NECTAR_DEG", 0.0,
                        "Shot.DPSI_DEG", 0.0)
                + unset(view, Level.PLACEHOLDER, "Shot timing and spread not measured",
                        "Shot.CMD_TO_RELEASE_POLLEN_S", 0.15, "Shot.CMD_TO_RELEASE_NECTAR_S", 0.15,
                        "Shot.SIGMA_WHEEL_REL", 0.01, "Shot.SIGMA_MODEL_LAT_M", 0.020, "Shot.SIGMA_MODEL_VERT_M", 0.030)
                + unset(view, Level.PLACEHOLDER, "Camera and laser trust not measured", "Loc.SIGMA_ANG_DEG", 0.1,
                        "World.WALL_ROBOT_RANGE_M", 0.0);
    }

    private int unset(TuningView view, Level level, String what, Object... nameAndPlaceholder) {
        StringBuilder names = new StringBuilder();
        String group = "";
        for (int i = 0; i < nameAndPlaceholder.length; i += 2) {
            String name = (String) nameAndPlaceholder[i];
            if (is(view, name, 0, (Double) nameAndPlaceholder[i + 1])) {
                boolean same = names.length() > 0 && name.startsWith(group);
                names.append(names.length() == 0 ? "set " : ", ").append(same ? name.substring(group.length()) : name);
                group = name.substring(0, name.indexOf('.') + 1);
            }
        }
        if (names.length() == 0) {
            return 0;
        }
        add(level, what, names.toString());
        return 1;
    }

    private static boolean is(TuningView view, String name, int element, double placeholder) {
        int slot = view == null ? -1 : view.slotOf(name, element);
        return slot >= 0 && view.getDouble(slot) == placeholder;
    }

    /** A WARNING in practice; a match build refuses the pull. */
    public Finding addPullBenchWarning(boolean benchPassed) {
        return benchPassed ? null : add(Level.WARNING, "Shovel bench test not recorded",
                "no test step for it yet: leave Shovel.PULL_BENCH_PASSED false (no FLOWER pull in a match build)");
    }

    public Finding addIndexerDirectionWarning(boolean verified) {
        return verified ? null : add(Level.WARNING, "Indexer direction not checked: slow, no shots",
                "tap LB in QB Gate Tuning; if it turns backward, set Indexer.DIRECTION_VERIFIED");
    }

    /** With an uncalibrated shot no automatic shot is fired: AUTO keeps its preloads. */
    public Finding addShotCalibrationWarning(int calStage) {
        return calStage >= ShotParams.STAGE_C2 ? null : add(Level.WARNING, "Shot not calibrated: AUTO will not shoot",
                "calibrate the shot, then set Shot.CAL_STAGE to " + ShotParams.STAGE_C2);
    }

    /** The INIT lines of the current configuration, for TeleOp and AUTO alike. */
    public void addConfigLines(TuningView view) {
        addPitSwitches(view);
        addShovelV2Placeholder();
        addBenchCalibrationPlaceholders(view);
        addUnsetTunables(view);
        int bench = view.slotOf("Shovel.PULL_BENCH_PASSED", 0);
        addPullBenchWarning(bench >= 0 && view.getBoolean(bench));
        int direction = view.slotOf("Indexer.DIRECTION_VERIFIED", 0);
        addIndexerDirectionWarning(direction >= 0 && view.getBoolean(direction));
        int stage = view.slotOf("Shot.CAL_STAGE", 0);
        addShotCalibrationWarning(stage < 0 ? 0 : view.getInt(stage));
    }
}
