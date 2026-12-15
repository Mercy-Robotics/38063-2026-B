package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * M1-PLAN.md 3.3 (the user, 2026-12-13: the shovel is for FLOWERs only, never a floor scoop): one writer of the shovel
 * command ({@code subsystems/Shovel}; the io shovel classes hold the fields), and no Floor, Scoop, Ground, or Pick
 * identifier anywhere in the shovel code, main and the sim shovel plant and IO alike (the same words
 * {@code QbConfigInvariantsTest} bans in the generated config). A source scan; comments and strings are blanked first.
 */
public class ShovelOwnerTest {
    /** Files that may assign the shovel command fields. */
    static final List<String> WRITERS = Arrays.asList(
            "io/ShovelIO.java", "io/ShovelInputs.java", "io/ShovelOutputs.java", "subsystems/Shovel.java");

    /** An assignment to the shovel command: {@code shovel.commanded = ...}, {@code shovelOut.positionCmd += ...}. */
    static final Pattern SHOVEL_WRITE = Pattern.compile(
            "\\b\\w*(?i:shovel)\\w*\\s*\\.\\s*(commanded|positionCmd)\\s*(=(?!=)|\\+=|-=|\\*=|/=)");

    /** A ShovelOutputs-typed local or field, so writes through any name are caught: {@code ShovelOutputs o}. */
    static final Pattern SHOVEL_OUTPUTS_VAR = Pattern.compile("\\bShovelOutputs\\s+(\\w+)");

    static final Pattern IDENT = Pattern.compile("\\b[A-Za-z_]\\w*\\b");
    static final Pattern FLOOR_OR_SCOOP = Pattern.compile("(?i)floor|scoop|ground|pick");

    @Test
    public void oneWriterOfTheShovelCommand() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(writesIn(f));
        }
        assertNoViolations("oneWriterOfTheShovelCommand", bad);
    }

    @Test
    public void noFloorOrScoopInTheShovelCode() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(floorNamesIn(f));
        }
        int simShovelFiles = 0;
        for (JavaFile f : SourceScan.javaFiles(SourceScan.teamTestDir())) {
            if (f.rel.startsWith("sim/") && f.name.toLowerCase().contains("shovel")) {
                simShovelFiles++;
                bad.addAll(floorNamesIn(f));
            }
        }
        assertEquals("the sim shovel plant, its v2 test, and the IO are scanned", 3, simShovelFiles);
        assertNoViolations("noFloorOrScoopInTheShovelCode", bad);
    }

    @Test
    public void scannersCatchBadCode() {
        assertEquals(1, writesIn(file("superstructure/Bad.java", "out.shovel.commanded = true;")).size());
        assertEquals(1, writesIn(file("auto/exec/Bad.java", "shovelOut.positionCmd += 0.1;")).size());
        assertEquals(1, writesIn(file("teleop/Bad.java", "void f(ShovelOutputs o) { o.positionCmd = 0.4; }")).size());
        assertEquals(0, writesIn(file("superstructure/Ok.java", "if (out.shovel.commanded == true) { }")).size());
        assertEquals(0, writesIn(file("superstructure/Ok.java", "out.shooter.hoodCommanded = true;")).size());
        assertEquals(0, writesIn(file("subsystems/Shovel.java", "out.shovel.commanded = true;")).size());

        assertEquals(1, floorNamesIn(file("subsystems/Shovel.java", "double floorPos = 0.1;")).size());
        assertEquals(1, floorNamesIn(file("superstructure/ShovelMachine.java", "enum S { SCOOP }")).size());
        assertEquals(1, floorNamesIn(file("config/Other.java", "double SHOVEL_FLOOR = 1;")).size());
        assertEquals(1, floorNamesIn(file("config/Other.java", "void shovelScoop() { }")).size());
        assertEquals(1, floorNamesIn(file("sim/ShovelPlant.java", "double groundAngle = 0;")).size());
        assertEquals(1, floorNamesIn(file("io/ShovelIO.java", "int PICKUP_POSE = 2;")).size());
        assertEquals(0, floorNamesIn(file("subsystems/Shovel.java", "// never a floor scoop\nint i = (int) Math.floor(x);"))
                .size());
        assertEquals(0, floorNamesIn(file("auto/routes/IntakeSource.java", "enum IntakeSource { FLOOR }")).size());
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    static List<String> writesIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        if (WRITERS.contains(f.rel)) {
            return out;
        }
        Matcher m = SHOVEL_WRITE.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " writes the shovel command (only subsystems/Shovel may)");
        }
        Matcher v = SHOVEL_OUTPUTS_VAR.matcher(f.code);
        while (v.find()) {
            Matcher w = Pattern.compile("\\b" + Pattern.quote(v.group(1))
                    + "\\s*\\.\\s*(commanded|positionCmd)\\s*(=(?!=)|\\+=|-=|\\*=|/=)").matcher(f.code);
            while (w.find()) {
                if (!f.code.substring(Math.max(0, w.start() - 40), w.start()).matches("(?s).*\\w*(?i:shovel)\\w*\\s*\\.\\s*$")) {
                    out.add(f.at(w.start()) + " writes the shovel command through " + v.group(1)
                            + " (only subsystems/Shovel may)");
                }
            }
        }
        return out;
    }

    static List<String> floorNamesIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        boolean shovelFile = f.name.toLowerCase().contains("shovel");
        String code = f.code.replaceAll("\\b(Strict)?Math\\s*\\.\\s*floor(Div|Mod)?\\b", "");
        Matcher m = IDENT.matcher(code);
        while (m.find()) {
            String id = m.group();
            if (!FLOOR_OR_SCOOP.matcher(id).find()) {
                continue;
            }
            if (shovelFile || id.toLowerCase().contains("shovel")) {
                out.add(f.at(m.start()) + " names '" + id + "' in the shovel code (FLOWER only, never a floor scoop)");
            }
        }
        return out;
    }

    private static JavaFile file(String rel, String text) {
        return new JavaFile(rel, text);
    }

    private static void assertNoViolations(String rule, List<String> bad) {
        if (!bad.isEmpty()) {
            fail(rule + ": " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
    }
}
