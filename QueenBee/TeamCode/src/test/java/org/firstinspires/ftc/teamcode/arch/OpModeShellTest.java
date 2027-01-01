package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.regex.Pattern;

import org.junit.Test;

/** The TeleOp shells only delegate to {@code TeleOpRunner}, so all robot logic runs in the tested program. */
public class OpModeShellTest {
    @Test
    public void teleOpShellsOnlyDelegate() {
        for (String rel : new String[] {"opmodes/QbTeleOp.java", "opmodes/QbManualTeleOp.java",
                "opmodes/QbShotPractice.java"}) {
            String code = SourceScan.mainFile(rel).code;
            assertTrue(rel + " delegates to TeleOpRunner", code.contains("new TeleOpRunner("));
            assertFalse(rel + " looks up no device", code.contains("hardwareMap"));
            assertFalse(rel + " reads no gamepad", code.contains("gamepad1") || code.contains("gamepad2"));
            assertFalse(rel + " has no control logic", Pattern.compile("\\b(while|for|switch)\\b").matcher(code).find());
        }
    }
}
