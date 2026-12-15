package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * Kinetic competition mode in the match OpModes (R704; README A13; ARCHITECTURE.md 14 and 23 risk A20; TEST-PLAN.md 4.1).
 * M0 source-scan form (M0-NOTES.md N6), replaced in M1 by the counting-{@code KineticPort} form:
 * <ul>
 *   <li>{@code QbAuto.init()} and {@code QbTeleOp.init()} call {@code Kinetic.competitionMode(true)} inside
 *       {@code if (MatchLock.MATCH_LOCK)}, before anything else in {@code init()} talks to Kinetic.</li>
 *   <li>{@code QbAuto} never calls {@code competitionMode(false)}: the AUTO-to-TeleOp transition is part of the match.</li>
 *   <li>In all team main code, {@code competitionMode(false)} appears only in {@code QbTeleOp.stop()} and
 *       {@code QbManualTeleOp.stop()} (M5, P7: the second TeleOp; later also the pit
 *       OpMode {@code QbPitUnlock} and KB-55's {@code QbBeta_55_B1Check}, added to {@link #MAY_CLEAR} with them).</li>
 *   <li>Each match OpMode's {@code loop()} calls {@code Kinetic.loop()} as its last statement.</li>
 * </ul>
 */
public class MatchOpModeCompetitionTest {
    static final List<String> MATCH_OPMODES = Arrays.asList("opmodes/QbAuto.java", "opmodes/QbTeleOp.java",
            "opmodes/QbManualTeleOp.java");

    /** "file#method" places that may call competitionMode(false). */
    static final List<String> MAY_CLEAR = Arrays.asList("opmodes/QbTeleOp.java#stop", "opmodes/QbManualTeleOp.java#stop");

    private static final Pattern COMPETITION_ON = Pattern.compile("\\bKinetic\\s*\\.\\s*competitionMode\\s*\\(\\s*true\\s*\\)");
    private static final Pattern COMPETITION_OFF = Pattern.compile("\\bcompetitionMode\\s*\\(\\s*false\\s*\\)");
    private static final Pattern GUARDED_ON = Pattern.compile(
            "\\bif\\s*\\(\\s*MatchLock\\s*\\.\\s*MATCH_LOCK\\s*\\)\\s*\\{?\\s*Kinetic\\s*\\.\\s*competitionMode\\s*\\(\\s*true\\s*\\)");
    private static final Pattern KINETIC_CALL = Pattern.compile("\\b(Kinetic|KineticSetup)\\s*\\.\\s*\\w+\\s*\\(");

    @Test
    public void matchOpModesTurnCompetitionModeOnFirstInInitUnderMatchLock() {
        for (String rel : MATCH_OPMODES) {
            JavaFile f = matchOpMode(rel);
            String init = methodBody(f, "init");
            assertNotNull(rel + " has no init()", init);
            assertTrue(rel + ": init() must call Kinetic.competitionMode(true) inside if (MatchLock.MATCH_LOCK)",
                    GUARDED_ON.matcher(init).find());
            Matcher first = KINETIC_CALL.matcher(init);
            assertTrue(rel + ": init() calls no Kinetic method", first.find());
            Matcher on = COMPETITION_ON.matcher(init);
            assertTrue(on.find());
            assertEquals(rel + ": competitionMode(true) must be the first Kinetic call in init()", first.start(), on.start());
        }
    }

    @Test
    public void autoNeverClearsCompetitionMode() {
        JavaFile auto = matchOpMode("opmodes/QbAuto.java");
        assertFalse("QbAuto must never call competitionMode(false): the AUTO-to-TeleOp transition is part of the match",
                COMPETITION_OFF.matcher(auto.code).find());
        assertNotNull("QbAuto.stop() must exist, so the rule is visible where a student would add a clear", methodBody(auto, "stop"));
    }

    @Test
    public void onlyTeleOpStopClearsCompetitionMode() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            Matcher m = COMPETITION_OFF.matcher(f.code);
            while (m.find()) {
                String where = f.rel + "#" + enclosingMethod(f.code, m.start());
                if (!MAY_CLEAR.contains(where)) {
                    bad.add(f.at(m.start()) + " calls competitionMode(false) in " + where + " (only " + MAY_CLEAR + " may)");
                }
            }
        }
        if (!bad.isEmpty()) {
            fail(String.join("\n", bad));
        }
        for (String rel : new String[]{"opmodes/QbTeleOp.java", "opmodes/QbManualTeleOp.java"}) {
            String stop = methodBody(matchOpMode(rel), "stop");
            assertNotNull(rel + ": stop() is missing", stop);
            assertTrue(rel + ": stop() clears competition mode only under MATCH_LOCK",
                    Pattern.compile("MatchLock\\s*\\.\\s*MATCH_LOCK").matcher(stop).find());
        }
    }

    @Test
    public void loopCallsKineticLoopLast() {
        for (String rel : MATCH_OPMODES) {
            String loop = methodBody(matchOpMode(rel), "loop");
            assertNotNull(rel + " has no loop()", loop);
            String[] statements = loop.trim().split(";");
            String last = statements[statements.length - 1].trim().isEmpty() && statements.length > 1
                    ? statements[statements.length - 2] : statements[statements.length - 1];
            assertTrue(rel + ": the last statement of loop() must be Kinetic.loop()",
                    last.replaceAll("\\s", "").equals("Kinetic.loop()"));
        }
    }

    @Test
    public void methodFinderReadsBodies() {
        JavaFile f = new JavaFile("opmodes/X.java",
                "class X {\n  @Override\n  public void init() {\n    if (a) { b(); }\n    c();\n  }\n"
                        + "  public void stop() { d(); }\n}\n");
        assertEquals("if (a) { b(); }\n    c();", methodBody(f, "init").trim());
        assertEquals("stop", enclosingMethod(f.code, f.code.indexOf("d()")));
        assertEquals("init", enclosingMethod(f.code, f.code.indexOf("b()")));
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    private static JavaFile matchOpMode(String rel) {
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.rel.equals(rel)) {
                return f;
            }
        }
        fail(rel + " is missing: the match OpModes are QbAuto and QbTeleOp in opmodes/");
        return null;
    }

    /** Body (between the braces) of the first method with this name and no parameters, or null. */
    static String methodBody(JavaFile f, String name) {
        Matcher m = Pattern.compile("\\b(public|protected)?\\s*void\\s+" + name + "\\s*\\(\\s*\\)\\s*\\{").matcher(f.code);
        if (!m.find()) {
            return null;
        }
        int open = m.end() - 1;
        int close = matchingBrace(f.code, open);
        return f.code.substring(open + 1, close);
    }

    /** Name of the method whose body holds this index ("?" outside any method). */
    static String enclosingMethod(String code, int index) {
        Matcher m = Pattern.compile("\\b(\\w+)\\s*\\([^()]*\\)\\s*(throws\\s+[\\w.,\\s]+)?\\{").matcher(code);
        String best = "?";
        while (m.find()) {
            String name = m.group(1);
            if (name.equals("if") || name.equals("for") || name.equals("while") || name.equals("switch")
                    || name.equals("catch") || name.equals("synchronized")) {
                continue;
            }
            int open = m.end() - 1;
            if (open < index && index < matchingBrace(code, open)) {
                best = name;
            }
        }
        return best;
    }

    private static int matchingBrace(String code, int open) {
        int depth = 0;
        for (int i = open; i < code.length(); i++) {
            char c = code.charAt(i);
            if (c == '{') {
                depth++;
            } else if (c == '}') {
                depth--;
                if (depth == 0) {
                    return i;
                }
            }
        }
        return code.length();
    }
}
