package org.firstinspires.ftc.teamcode.config;

import org.junit.Test;

import java.util.List;

import static org.junit.Assert.assertEquals;

/** {@code docs/CONTROLS.md} equals the text made from {@link Bindings}; {@code -Pqb.writeControls=true} writes it. */
public class ControlsDocsTest {
    @Test
    public void controlsMdEqualsTheGeneratedText() {
        String want = markdown();
        if (BindingsTest.ControlsFiles.writing()) {
            BindingsTest.ControlsFiles.write(BindingsTest.ControlsFiles.controlsMd(), want);
        }
        assertEquals("docs/CONTROLS.md is stale: rerun with -Pqb.writeControls=true", want,
                BindingsTest.ControlsFiles.read(BindingsTest.ControlsFiles.controlsMd()));
    }

    private static String markdown() {
        StringBuilder sb = new StringBuilder("# Queen Bee controls\n\n"
                + "Generated from `config/Bindings.java` by `ControlsDocsTest`; do not edit by hand. Rewrite it with\n"
                + "`.\\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests \"*ControlsDocsTest\""
                + " -Pqb.writeControls=true`.\n\n"
                + "Xbox names: Menu = START, View = BACK. Pad \"either\" = gamepad 1 or 2. Every action after PLAY is a"
                + " hold, except Menu,\nthe gamepad 2 target picker and hint presses, and the MANUAL preset steps."
                + " Mode changes are 1 s holds. A, B, and\nMenu are never used in INIT."
                + " Kinetic's competition-mode auto picker does not run in QB Auto; the INIT rows below are its\n"
                + "only INIT controls.\n\n"
                + "**A fifth ball in the robot (G407):** push it out at once, before the next shot: let go of RB, hold A"
                + " until the extra ball is out on the floor, and drive away from it. The robot's count can miss it, so"
                + " watch the intake.\n");
        for (Bindings.OpMode o : Bindings.OpMode.values()) {
            sb.append("\n## ").append(o.driverStationName).append("\n");
            for (Bindings.Phase ph : Bindings.Phase.values()) {
                List<Bindings.Row> rows = Bindings.rows(o, ph);
                if (rows.isEmpty()) {
                    continue;
                }
                sb.append("\n### ").append(ph == Bindings.Phase.INIT ? "INIT" : "After PLAY").append("\n\n");
                sb.append("| Control | Pad | Kind | Modes | Label | What it does |\n");
                sb.append("|---|---|---|---|---|---|\n");
                for (Bindings.Row r : rows) {
                    String modes = ph == Bindings.Phase.INIT ? "" : Bindings.modeText(r.modes);
                    sb.append("| ").append(String.join(" | ", r.control.shortName, r.pad.text, r.kind.text, modes,
                            r.label, r.booklet)).append(" |\n");
                }
            }
        }
        return sb.toString();
    }
}
