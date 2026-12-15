package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;

/**
 * The TeleOp shells stay thin (M5-PLAN.md 1.1 CORE B, 7 step 3): {@code QbTeleOp} and {@code QbManualTeleOp} are 60
 * lines or fewer and only delegate to {@code TeleOpRunner} (no device lookups, no gamepad reads, no control logic), so
 * everything the robot does runs in the pure, tested program. The three tuning shells are not built yet (M5-REPORT.md).
 */
public class OpModeShellTest {
    static final String[] SHELLS = {"opmodes/QbTeleOp.java", "opmodes/QbManualTeleOp.java"};
    static final int MAX_LINES = 60;

    @Test
    public void teleOpShellsAreShortAndOnlyDelegate() {
        for (String rel : SHELLS) {
            String src = SimFiles.read(new File(SimFiles.teamMainDir(), rel));
            int lines = src.split("\n", -1).length;
            assertTrue(rel + " has " + lines + " lines (at most " + MAX_LINES + ")", lines <= MAX_LINES);
            String code = src.replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\n]*", "");
            assertTrue(rel + " delegates to TeleOpRunner", code.contains("new TeleOpRunner("));
            assertFalse(rel + " looks up no device", code.contains("hardwareMap"));
            assertFalse(rel + " reads no gamepad", code.contains("gamepad1") || code.contains("gamepad2"));
            assertFalse(rel + " has no control logic", code.matches("(?s).*\\b(while|for|switch)\\b.*"));
            assertTrue(rel + " ends loop() with Kinetic.loop()", code.contains("Kinetic.loop();"));
        }
    }
}
