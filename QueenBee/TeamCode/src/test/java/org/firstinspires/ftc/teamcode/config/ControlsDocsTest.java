package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@code docs/CONTROLS.md} equals the text {@link Bindings#controlsMarkdown()} generates (PORT-MAP.md 6.8, ported
 * {@code ControlsDocsTest}). With {@code -Pqb.writeControls=true} it writes the file first (M5-PLAN.md G26).
 */
public class ControlsDocsTest {
    @Test
    public void controlsMdEqualsTheGeneratedText() {
        String want = Bindings.controlsMarkdown();
        if (BindingsTest.ControlsFiles.writing()) {
            BindingsTest.ControlsFiles.write(BindingsTest.ControlsFiles.controlsMd(), want);
        }
        assertEquals("docs/CONTROLS.md is stale: rerun with -Pqb.writeControls=true", want,
                BindingsTest.ControlsFiles.read(BindingsTest.ControlsFiles.controlsMd()));
    }

    @Test
    public void theDocNamesEveryOpModeAndNoLocalPath() {
        String md = Bindings.controlsMarkdown();
        for (Bindings.OpMode o : Bindings.OpMode.values()) {
            assertTrue(o.driverStationName, md.contains("## " + o.driverStationName));
        }
        assertTrue(!md.contains("C:\\") && !md.contains("/Users/"));
    }
}
