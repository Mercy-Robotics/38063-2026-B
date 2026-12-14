package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * The Kinetic roadmap rule for thin adapters (ARCHITECTURE.md 0 and 4, TEST-PLAN.md 4.1): every class in
 * {@code kinetic/gaps} is headed {@code KINETIC-GAP <id>: remove when <condition>}, and its id names a request in
 * {@code docs/design/kinetic-requests.md}. Vacuous in M0 (no class in {@code kinetic/gaps} yet), so the first adapter in M1
 * cannot skip it (review m3, 2026-12-14).
 */
public class GapAdapterHeaderTest {
    static final String GAPS_PACKAGE = "kinetic/gaps";
    static final Pattern HEADER = Pattern.compile("KINETIC-GAP\\s+([A-Z][A-Z0-9-]*):\\s+remove when\\s+\\S");

    @Test
    public void everyGapAdapterIsHeadedAndNamesARequest() {
        String requests = SourceScan.read(new File(SourceScan.repoRoot(), "docs/design/kinetic-requests.md").toPath());
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.pkg.equals(GAPS_PACKAGE)) {
                bad.addAll(problems(f, requests));
            }
        }
        if (!bad.isEmpty()) {
            fail("gapAdapterHeaders: " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
    }

    @Test
    public void theCheckCatchesAMissingHeaderAndAnUnknownId() {
        String requests = "### G42. Test guard\n";
        assertEquals(0, problems(new JavaFile(GAPS_PACKAGE + "/Ok.java",
                "/** KINETIC-GAP G42: remove when a pin carries a public KineticTestGuard. */\nclass Ok {}"), requests).size());
        assertEquals(1, problems(new JavaFile(GAPS_PACKAGE + "/NoHeader.java", "/** A helper. */\nclass NoHeader {}"),
                requests).size());
        assertEquals(1, problems(new JavaFile(GAPS_PACKAGE + "/NoRemoval.java", "/** KINETIC-GAP G42. */\nclass NoRemoval {}"),
                requests).size());
        assertEquals(1, problems(new JavaFile(GAPS_PACKAGE + "/Unknown.java",
                "/** KINETIC-GAP G999: remove when 1.10.0 lands. */\nclass Unknown {}"), requests).size());
        assertTrue(HEADER.matcher("// KINETIC-GAP SOLO-C: remove when the Phase C re-cut lands").find());
    }

    static List<String> problems(JavaFile f, String requests) {
        List<String> out = new ArrayList<>();
        Matcher m = HEADER.matcher(f.text);
        if (!m.find()) {
            out.add(f.rel + " has no 'KINETIC-GAP <id>: remove when <condition>' header");
        } else if (!Pattern.compile("\\b" + Pattern.quote(m.group(1)) + "\\b").matcher(requests).find()) {
            out.add(f.rel + " names " + m.group(1) + ", which docs/design/kinetic-requests.md does not list");
        }
        return out;
    }
}
