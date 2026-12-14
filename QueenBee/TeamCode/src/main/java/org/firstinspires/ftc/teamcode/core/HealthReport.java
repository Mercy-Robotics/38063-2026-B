package org.firstinspires.ftc.teamcode.core;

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

        Finding(Level level, String what, String fix) {
            this.level = level;
            this.what = what;
            this.fix = fix;
        }

        /** The Driver Station line: what, then the fix. */
        public String line() {
            return fix.isEmpty() ? what : what + ": " + fix;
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
}
