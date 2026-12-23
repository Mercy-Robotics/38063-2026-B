package org.firstinspires.ftc.teamcode.arch;

import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertNoViolations;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.matches;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.io.hardware.HubLogFiles;

/**
 * The hub log is file-only, so it stays on in competition mode (R704): its viewer entries are on, and its writer names no
 * network class, no Kinetic, and no competition-mode check.
 */
public class HubLogCompetitionTest {
    private static final String[] WRITER_FILES = {"logging/AScopeView.java", "logging/AScopeContract.java",
            "logging/AScopeFrame.java", "logging/WpiStruct.java", "logging/HubLogName.java", "logging/LogFolder.java",
            "io/hardware/HubLogFiles.java"};
    private static final Pattern STREAMING = Pattern.compile(
            "\\b(java\\.net|Socket|DatagramSocket|URL|HttpURLConnection|com\\.kinetic|Kinetic|MatchLock|competitionMode|"
                    + "NetworkTables?|WebSocket)\\b");

    @Test
    public void theViewIsOnByDefault() {
        assertTrue(HubLogFiles.ASCOPE_VIEW);
    }

    @Test
    public void theWriterNeverStreamsAndNeverAsksAboutCompetitionMode() {
        List<String> bad = new ArrayList<>();
        for (String rel : WRITER_FILES) {
            JavaFile f = SourceScan.mainFile(rel);
            bad.addAll(matches(f, f.code, STREAMING, "(the hub writer is file-only)"));
        }
        assertNoViolations(bad);
    }
}
