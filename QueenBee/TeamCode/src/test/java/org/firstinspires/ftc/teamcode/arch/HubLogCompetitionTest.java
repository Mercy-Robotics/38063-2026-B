package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.junit.Test;

/**
 * The hub writer in competition mode (docs/SIM-VIEW.md 6; R704): it is file-only, so it stays on in a match. The
 * committed switch is on; the writer's classes never stream (no socket, no URL, no Kinetic, no network import) and never
 * ask whether competition mode is on, so the same entries reach the file in practice and in a match. The behavior with
 * competition mode on is {@code HubViewLogTest.competitionModeStillWritesTheViewerEntries}.
 */
public class HubLogCompetitionTest {
    static final List<String> WRITER_FILES = Arrays.asList("logging/AScopeView.java", "logging/AScopeContract.java",
            "logging/AScopeFrame.java", "logging/WpiStruct.java", "logging/HubLogName.java", "logging/LogFolder.java",
            "io/hardware/HubLogFiles.java");

    private static final Pattern STREAMING = Pattern.compile(
            "\\b(java\\.net|Socket|DatagramSocket|URL|HttpURLConnection|com\\.kinetic|Kinetic|MatchLock|competitionMode|"
                    + "NetworkTables?|WebSocket)\\b");

    @Test
    public void theViewIsOnByDefault() {
        assertTrue("QbTuning.Log.ASCOPE_VIEW is committed on (file-only, within budget)", QbTuning.Log.ASCOPE_VIEW);
        JavaFile tuning = file("config/QbTuning.java");
        assertTrue(Pattern.compile("\\bASCOPE_VIEW\\s*=\\s*true\\s*;").matcher(tuning.code).find());
    }

    @Test
    public void theWriterNeverStreamsAndNeverAsksAboutCompetitionMode() {
        List<String> bad = new ArrayList<>();
        int seen = 0;
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!WRITER_FILES.contains(f.rel)) {
                continue;
            }
            seen++;
            java.util.regex.Matcher m = STREAMING.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + ": " + m.group());
            }
            for (String imp : f.imports()) {
                if (STREAMING.matcher(imp).find()) {
                    bad.add(f.rel + " imports " + imp);
                }
            }
        }
        assertEquals("every writer file was scanned", WRITER_FILES.size(), seen);
        assertFalse("the hub writer is file-only (R704): " + bad, !bad.isEmpty());
    }

    private static JavaFile file(String rel) {
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.rel.equals(rel)) {
                return f;
            }
        }
        throw new AssertionError(rel + " not found");
    }
}
