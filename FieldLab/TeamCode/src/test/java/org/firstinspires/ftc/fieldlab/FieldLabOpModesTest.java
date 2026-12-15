package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Source scan of the FieldLab OpModes (M2-PLAN.md 4.2, 4.4): every OpMode is an {@code @TeleOp} named
 * {@code FL-xx <Name>} in group {@code FieldLab}, runs through {@link FieldLabOpMode} (the guard and the screen), never
 * imports team code, never declares tunables or saves them, and the names are the runbook's (FIELDLAB-RUNBOOK.md).
 */
public class FieldLabOpModesTest {
    /** The OpMode names the runbook uses, one per card run kind. */
    static final String[] NAMES = {"FL-00 Session Info", "FL-01 Hub Costs", "FL-02 Loop Histogram",
        "FL-02 First Two Seconds", "FL-03 CPU Factor", "FL-09 Limelight Latency", "FL-10 HIVE Tags", "FL-15 SD Stall",
        "FL-16 Pinpoint Facts"};

    private static final Pattern TELEOP = Pattern.compile(
            "@TeleOp\\s*\\(\\s*name\\s*=\\s*\"([^\"]*)\"\\s*,\\s*group\\s*=\\s*\"([^\"]*)\"\\s*\\)");
    private static final Pattern AUTONOMOUS = Pattern.compile("@Autonomous\\b");
    private static final Pattern DISABLED = Pattern.compile("@Disabled\\b");

    private static File sourceDir() {
        File dir = new File(FieldLabManifestTest.projectRoot(), "TeamCode/src/main/java/org/firstinspires/ftc/fieldlab");
        assertTrue(dir + " missing", dir.isDirectory());
        return dir;
    }

    private static List<File> sources() {
        File[] files = sourceDir().listFiles((d, n) -> n.endsWith(".java"));
        assertNotNull(files);
        List<File> list = new ArrayList<>(Arrays.asList(files));
        list.sort((a, b) -> a.getName().compareTo(b.getName()));
        return list;
    }

    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    @Test
    public void everyOpModeIsANamedFieldLabTeleOpThroughTheBase() throws Exception {
        TreeSet<String> names = new TreeSet<>();
        for (File f : sources()) {
            String src = read(f);
            assertFalse(f.getName() + ": FieldLab has no autonomous OpModes", AUTONOMOUS.matcher(src).find());
            assertFalse(f.getName() + ": no @Disabled cards", DISABLED.matcher(src).find());
            Matcher m = TELEOP.matcher(src);
            if (!m.find()) {
                assertFalse(f.getName() + " is an OpMode without @TeleOp",
                        src.matches("(?s).*\\bclass\\s+\\w+\\s+extends\\s+(FieldLabOpMode|OpMode|LinearOpMode)\\b.*")
                                && !src.contains("abstract class"));
                continue;
            }
            String name = m.group(1);
            assertTrue(f.getName() + ": name '" + name + "' is not FL-xx <Name>",
                    name.matches("FL-\\d\\d [A-Z][A-Za-z0-9 ]+"));
            assertEquals(f.getName() + ": group", "FieldLab", m.group(2));
            assertTrue(f.getName() + ": the card id is a CardFormat card",
                    Arrays.asList(CardFormat.CARDS).contains(name.substring(0, 5)));
            assertTrue(f.getName() + ": every card runs through FieldLabOpMode (guard and screen)",
                    src.matches("(?s).*\\bclass\\s+\\w+\\s+extends\\s+FieldLabOpMode\\b.*"));
            assertTrue(f.getName() + ": card() returns the OpMode name",
                    src.contains("return \"" + name + "\";"));
            assertFalse(f.getName() + ": one @TeleOp per file", m.find());
            assertTrue("duplicate name " + name, names.add(name));
        }
        assertEquals(new TreeSet<>(Arrays.asList(NAMES)), names);
    }

    @Test
    public void theBaseIsIterativeAndUsesTheGuardAndTheScreen() throws Exception {
        String base = read(new File(sourceDir(), "FieldLabOpMode.java"));
        assertTrue(base.matches("(?s).*abstract class FieldLabOpMode extends OpMode\\b.*"));
        assertTrue(base.contains("new FieldLabGuard("));
        assertTrue(base.contains("new FieldLabScreen("));
        assertTrue("zero power on stop", base.contains("zeroAll()"));
    }

    @Test
    public void noTeamCodeNoTunablesNoTunableSaves() throws Exception {
        for (File f : sources()) {
            String src = read(f);
            assertFalse(f.getName() + " imports team code", src.contains("org.firstinspires.ftc.teamcode"));
            assertFalse(f.getName() + " declares a tunable", src.contains("KineticTunable"));
            assertFalse(f.getName() + " touches tunables", src.matches("(?s).*Kinetic\\s*\\.\\s*tunables.*"));
            assertFalse(f.getName() + " saves tunables", src.contains("saveTunables"));
        }
    }

    @Test
    public void kineticTopicsAreUnderFieldLab() throws Exception {
        Pattern put = Pattern.compile("Kinetic\\.put\\(\\s*\"([^\"]*)\"");
        for (File f : sources()) {
            Matcher m = put.matcher(read(f));
            while (m.find()) {
                assertTrue(f.getName() + ": topic " + m.group(1), m.group(1).startsWith("FieldLab/"));
            }
        }
        for (String topic : new String[] {FieldLabScreen.TOPIC_CARD, FieldLabScreen.TOPIC_STEP,
            FieldLabScreen.TOPIC_PROGRESS, FieldLabScreen.TOPIC_FILE, FieldLabScreen.TOPIC_STATE}) {
            assertTrue(topic, topic.startsWith("FieldLab/"));
        }
    }

    @Test
    public void theScreenAlwaysStartsWithTheBanner() {
        assertEquals("FIELDLAB, NOT FOR MATCHES", FieldLabScreen.BANNER);
        FieldLabScreen s = new FieldLabScreen("FL-01 Hub Costs");
        assertEquals(FieldLabScreen.BANNER, s.lines().get(0));
        s.step("x").progress("y").file("z").line("w");
        assertEquals(FieldLabScreen.BANNER, s.lines().get(0));
        s.clear();
        assertEquals(FieldLabScreen.BANNER, s.lines().get(0));
    }

    @Test
    public void theRunbookNamesEveryOpMode() throws Exception {
        File runbook = new File(FieldLabManifestTest.projectRoot().getParentFile(), "docs/m2/FIELDLAB-RUNBOOK.md");
        if (!runbook.isFile()) {
            return; // FieldLab built on its own
        }
        String text = read(runbook);
        for (String name : NAMES) {
            assertTrue("FIELDLAB-RUNBOOK.md does not name " + name + " exactly", text.contains(name));
        }
    }

    @Test
    public void movingCardsSayHowTheyStart() throws Exception {
        String[][] kinds = {{"Fl01HubCosts.java", "Kind.STAND_BACK"}, {"Fl02LoopHistogram.java", "Kind.STAND_BACK"},
            {"Fl09LimelightLatency.java", "Kind.STAND_BACK"}, {"Fl09LimelightLatency.java", "guard.mustStop("},
            {"Fl09LimelightLatency.java", "TURN_CLAMP"}, {"Fl09LimelightLatency.java", "HeadingCheck"},
            {"Fl01HubCosts.java", "Place.BLOCKS"}, {"Fl16PinpointFacts.java", "DELIBERATE ZERO WHILE MOVING"}};
        for (String[] k : kinds) {
            assertTrue(k[0] + " lacks " + k[1], read(new File(sourceDir(), k[0])).contains(k[1]));
        }
    }

    /**
     * The row words the analyzer reads come from {@link CardFormat} and {@code FieldLabKeys}, never retyped as literals
     * in a card (M2 integration: a retyped word that drifts is a row the analyzer silently drops).
     */
    @Test
    public void rowWordsComeFromTheSharedConstants() throws Exception {
        List<String> words = new ArrayList<>(Arrays.asList(CardFormat.FL01_SECTIONS));
        words.addAll(Arrays.asList(CardFormat.FL01_CONTEXT_KINDS));
        words.addAll(Arrays.asList(CardFormat.FL16_CONTEXT_KEYS));
        words.addAll(Arrays.asList(CardFormat.FL02_MIX_FIRST_TWO_S, CardFormat.FL03_K7_GRID, CardFormat.FL10_MODE_POSES,
                CardFormat.FL16_TIMEOUT, CardFormat.FL16_PINPOINT_DRIFT_DEG, CardFormat.H_CHECKSUMS,
                CardFormat.H_DROPPED_ROWS, CardFormat.H_RECORD_BYTES, CardFormat.H_PIPELINE,
                org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx.REPORTED_CHANGED));
        List<String> found = new ArrayList<>();
        for (File f : sources()) {
            String src = read(f);
            for (String w : words) {
                if (src.contains("\"" + w + "\"") || src.contains("\"" + w + ".")) {
                    found.add(f.getName() + ": \"" + w + "\"");
                }
            }
        }
        assertTrue("retyped row words (use the CardFormat or FieldLabKeys constant): " + found, found.isEmpty());
    }

    /**
     * FieldLab's only OpModes are its FL-xx cards (M2 review M6; decision K2): every {@code @TeleOp} or
     * {@code @Autonomous} anywhere in FieldLab's sources (the pinned Kinetic copy included) is a FieldLab card or a file
     * {@code TeamCode/build.gradle} leaves out of the compile, and the compiled classes, when present, leave those out.
     */
    @Test
    public void onlyFieldLabCardsAreOpModes() throws Exception {
        File root = FieldLabManifestTest.projectRoot();
        String gradle = read(new File(root, "TeamCode/build.gradle"));
        Matcher ex = Pattern.compile("'(com/kinetic/[^']+\\.java)'").matcher(gradle);
        TreeSet<String> excluded = new TreeSet<>();
        while (ex.find()) {
            excluded.add(ex.group(1));
        }
        assertTrue("build.gradle lists the Kinetic OpModes it leaves out", excluded.size() >= 4);
        File src = new File(root, "TeamCode/src/main/java");
        List<File> all = new ArrayList<>();
        collect(src, all);
        Pattern opMode = Pattern.compile("(?m)^\\s*@(TeleOp|Autonomous)\\b");
        TreeSet<String> found = new TreeSet<>();
        for (File f : all) {
            String rel = src.toPath().relativize(f.toPath()).toString().replace('\\', '/');
            if (!opMode.matcher(read(f)).find()) {
                continue;
            }
            found.add(rel);
            assertTrue(rel + " is an OpMode in the FieldLab APK that is not an FL-xx card",
                    rel.startsWith("org/firstinspires/ftc/fieldlab/") || excluded.contains(rel));
        }
        assertTrue("the excluded files are real OpModes of the copy: " + excluded, found.containsAll(excluded));
        File classes = new File(root, "TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes");
        if (classes.isDirectory()) {
            assertTrue("the compile ran: " + classes, new File(classes, "org/firstinspires/ftc/fieldlab/Fl01HubCosts.class")
                    .isFile());
            for (String rel : excluded) {
                File c = new File(classes, rel.replace(".java", ".class"));
                assertFalse(c + " is compiled into the FieldLab APK", c.isFile());
            }
        }
    }

    private static void collect(File dir, List<File> out) {
        File[] files = dir.listFiles();
        if (files == null) {
            return;
        }
        for (File f : files) {
            if (f.isDirectory()) {
                collect(f, out);
            } else if (f.getName().endsWith(".java")) {
                out.add(f);
            }
        }
    }
}
