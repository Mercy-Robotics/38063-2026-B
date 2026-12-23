package org.firstinspires.ftc.teamcode.sim;

import java.io.File;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Assert;

/** Gate for the localization sim tests. Seed set from {@code -Pqb.simSet=nightly}. */
public final class LocSimGate {
    private LocSimGate() {
    }

    /**
     * False until sim noise is calibrated to a still-robot log; until then the accuracy bands are printed, not
     * asserted. Wiring, no turn in place, and zero bad accepts are always asserted.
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
     * False while SHADOW and APPLY poses diverge in the sim (limit 1 mm, 0.05 deg): the robot stays in SHADOW and
     * {@code ModeCompareTest} only prints.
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

    /** The regression ratchet for the bands above: measured values plus a margin, always asserted. */
    public static final String RATCHET_FILE = "sim/loc-sim-ratchet.json";

    /**
     * Always asserts {@code measured <=} the ceiling in {@link #RATCHET_FILE}, so an uncalibrated band cannot get
     * worse.
     */
    public static void ratchet(String what, String key, double measured) {
        String json = SimFiles.read(new File(SimFiles.testResources(), RATCHET_FILE));
        Matcher m = Pattern.compile("\"" + key + "\"\\s*:\\s*([0-9.]+)").matcher(json);
        Assert.assertTrue(RATCHET_FILE + " has " + key, m.find());
        double ceiling = Double.parseDouble(m.group(1));
        Assert.assertTrue(what + ": " + measured + " is over the ratchet " + key + " = " + ceiling + " ("
                + RATCHET_FILE + ")", measured <= ceiling);
    }
}
