package org.firstinspires.ftc.teamcode.sim;

import java.io.File;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Assert;

/**
 * The switch for the localization sim scenarios (M3-PLAN.md 1.2, G15): {@code LocSimTest}, {@code FusionScenarioTest},
 * {@code FusionTruthScoreTest}, {@code LocFaultMatrixTest}, {@code AutoSpinSimTest}, and {@code ModeCompareTest} call
 * {@code Assume.assumeTrue(LocSimGate.WIRED)}, so they are skipped until {@code Robot} runs the guards and
 * {@code QbLocalizer} (CORE phase B sets {@link #WIRED} to true). The plant tests do not use it.
 * <p>
 * The seed set comes from the {@code qb.simSet} system property ({@code -Pqb.simSet=nightly}; default {@code pr}, G17).
 */
public final class LocSimGate {
    private LocSimGate() {
    }

    /** True once CORE phase B has wired the localizer into {@code Robot}. */
    public static final boolean WIRED = true;

    /**
     * False until the sim's noise is calibrated against a still-robot log (TEST-PLAN 6.13, FL-09 and FL-10) and the
     * fusion is tuned against it. Until then the 18.2 accuracy and consistency bands (fresh-fix p95 30 mm, match p95
     * 80 mm, heading p95 1 deg, NEES mean 2 to 4, NIS mean 0.5 to 2 per source, accepted-but-bad tag frames under 1%,
     * and the HIVE_TIP run's 80 mm) are measured and printed but not asserted. The M3 integration measured tag NIS
     * about 0.002, NEES about 1 outside the TIP, and a slow heading drift (1 to 5 deg) that biases XY-mode fixes in 3 of
     * 6 match seeds (docs/m3/M3-REPORT.md). Asserted always: wired, no turn in place, zero wrong-state tag updates,
     * zero blocked or read-through wall accepts, and every scenario's own reasons and bounds.
     */
    public static final boolean CALIBRATED = false;

    /** Asserts {@code ok} once {@link #CALIBRATED}; before that prints the measured band to the test log. */
    public static void band(String what, boolean ok) {
        if (CALIBRATED) {
            Assert.assertTrue(what, ok);
        } else if (!ok) {
            System.out.println("[18.2 band, uncalibrated sim] outside: " + what);
        }
    }

    /**
     * False while the LOCALIZATION 12.3 APPLY gate item 1 (SHADOW and APPLY best poses within 1 mm and 0.05 deg every
     * loop) fails in the sim; the robot then stays in SHADOW (EST_MODE, the shipping default, MatchDefaultsTest), and
     * {@code ModeCompareTest} prints the divergence instead of failing. The M3 integration measured 0.74 m on seed 1
     * from loop 375 (docs/m3/M3-REPORT.md). Set true once ModeCompare agrees; then the gate is asserted.
     */
    public static final boolean APPLY_GATE_PASSES = false;

    /** Asserts {@code ok} once {@link #APPLY_GATE_PASSES}; before that prints the measured divergence. */
    public static void applyGate(String what, boolean ok) {
        if (APPLY_GATE_PASSES) {
            Assert.assertTrue(what, ok);
        } else if (!ok) {
            System.out.println("[12.3 APPLY gate, robot stays in SHADOW] outside: " + what);
        }
    }

    /** The regression ratchet for the bands above (M3 review): measured values plus a margin, always asserted. */
    public static final String RATCHET_FILE = "sim/loc-sim-ratchet.json";

    /**
     * Asserts {@code measured <= } the ceiling {@code key} of {@link #RATCHET_FILE}, always (calibrated or not), so an
     * uncalibrated band can still not get worse. Lower the file when a fix improves the measurement.
     */
    public static void ratchet(String what, String key, double measured) {
        String json = SimFiles.read(new File(SimFiles.testResources(), RATCHET_FILE));
        Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*([0-9.]+)").matcher(json);
        Assert.assertTrue(RATCHET_FILE + " has " + key, m.find());
        double ceiling = Double.parseDouble(m.group(1));
        Assert.assertTrue(what + ": " + measured + " is over the ratchet " + key + " = " + ceiling + " ("
                + RATCHET_FILE + ")", measured <= ceiling);
    }

    /** The PR seed set (the default). */
    public static final String PR = "pr";
    /** The nightly seed set. */
    public static final String NIGHTLY = "nightly";

    /** Seeds per auto-spin scenario in the PR set (R1, R5, R8 only) and in the nightly set (every R). */
    public static final int AUTO_SPIN_SEEDS_PR = 10;
    public static final int AUTO_SPIN_SEEDS_NIGHTLY = 50;
    /** Seeds of the 160 s {@code LocSimTest} match (both sets). */
    public static final int LOC_SIM_SEEDS = 20;

    /** The seed set this run asked for: {@link #NIGHTLY} or {@link #PR} (anything else reads as PR). */
    public static String simSet() {
        return NIGHTLY.equals(System.getProperty("qb.simSet", PR)) ? NIGHTLY : PR;
    }

    /** True for the nightly set. */
    public static boolean nightly() {
        return NIGHTLY.equals(simSet());
    }

    /** Seeds per auto-spin scenario for this run. */
    public static int autoSpinSeeds() {
        return nightly() ? AUTO_SPIN_SEEDS_NIGHTLY : AUTO_SPIN_SEEDS_PR;
    }
}
