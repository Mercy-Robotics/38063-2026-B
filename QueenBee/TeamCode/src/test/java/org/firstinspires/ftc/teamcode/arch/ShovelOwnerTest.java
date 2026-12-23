package org.firstinspires.ftc.teamcode.arch;

import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertCaught;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertClean;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertNoViolations;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertPasses;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.matches;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;

/**
 * Only {@code subsystems/Shovel} writes the shovel command, and nothing in the shovel code is named for a floor pickup: the
 * shovel is for FLOWERs only, never a floor scoop.
 */
public class ShovelOwnerTest {
    /** The owner, and the io classes that hold the fields. */
    private static final List<String> WRITERS = Arrays.asList(
            "io/ShovelIO.java", "io/ShovelInputs.java", "io/ShovelOutputs.java", "subsystems/Shovel.java");
    private static final String ASSIGNED = "\\s*\\.\\s*(commanded|positionCmd)\\s*(=(?!=)|\\+=|-=|\\*=|/=)";
    private static final Pattern SHOVEL_WRITE = Pattern.compile("\\b\\w*(?i:shovel)\\w*" + ASSIGNED);
    /** So a write through any variable name is caught. */
    private static final Pattern SHOVEL_OUTPUTS_VAR = Pattern.compile("\\bShovelOutputs\\s+(\\w+)");
    private static final Pattern FLOOR_NAME = Pattern.compile("\\b(?=[a-z_]\\w*)\\w*(floor|scoop|ground|pick)\\w*",
            Pattern.CASE_INSENSITIVE);

    @Test
    public void oneWriterOfTheShovelCommand() {
        assertClean(ShovelOwnerTest::writes);
    }

    @Test
    public void noFloorOrScoopInTheShovelCode() {
        assertClean(ShovelOwnerTest::floorNames);
        List<String> bad = new ArrayList<>();
        int simShovelFiles = 0;
        for (JavaFile f : SourceScan.javaFiles(SourceScan.teamTestDir())) {
            if (f.rel.startsWith("sim/") && isShovel(f.name)) {
                simShovelFiles++;
                bad.addAll(floorNames(f));
            }
        }
        assertTrue("the sim shovel plant and IO are scanned", simShovelFiles >= 2);
        assertNoViolations(bad);
    }

    @Test
    public void scannersCatchBadCode() {
        assertCaught(ShovelOwnerTest::writes, "teleop/Bad.java", "out.shovel.commanded = true;",
                "shovelOut.positionCmd += 0.1;", "void f(ShovelOutputs o) { o.positionCmd = 0.4; }");
        assertPasses(ShovelOwnerTest::writes, "superstructure/Ok.java", "if (out.shovel.commanded == true) { }",
                "out.shooter.hoodCommanded = true;");
        assertPasses(ShovelOwnerTest::writes, "subsystems/Shovel.java", "out.shovel.commanded = true;");
        assertCaught(ShovelOwnerTest::floorNames, "subsystems/Shovel.java", "double floorPos = 0.1;", "enum S { SCOOP }",
                "double groundAngle = 0;", "int PICKUP_POSE = 2;");
        assertCaught(ShovelOwnerTest::floorNames, "config/Other.java", "double SHOVEL_FLOOR = 1;", "void shovelScoop() { }");
        assertPasses(ShovelOwnerTest::floorNames, "subsystems/Shovel.java",
                "// never a floor scoop\nint i = (int) Math.floor(x);");
        assertPasses(ShovelOwnerTest::floorNames, "auto/routes/IntakeSource.java", "enum IntakeSource { FLOOR }");
    }

    private static List<String> writes(JavaFile f) {
        List<String> out = new ArrayList<>();
        if (WRITERS.contains(f.rel)) {
            return out;
        }
        out.addAll(matches(f, f.code, SHOVEL_WRITE, "(only subsystems/Shovel may)"));
        Matcher v = SHOVEL_OUTPUTS_VAR.matcher(f.code);
        while (v.find()) {
            out.addAll(matches(f, f.code, Pattern.compile("(?<![\\w.])" + v.group(1) + ASSIGNED),
                    "(only subsystems/Shovel may)"));
        }
        return out;
    }

    private static List<String> floorNames(JavaFile f) {
        List<String> out = new ArrayList<>();
        Matcher m = FLOOR_NAME.matcher(f.code);
        while (m.find()) {
            boolean mathFloor = m.group().matches("floor(Div|Mod)?")
                    && f.code.substring(0, m.start()).matches("(?s).*\\b(Strict)?Math\\s*\\.\\s*");
            if (!mathFloor && (isShovel(f.name) || isShovel(m.group()))) {
                out.add(f.at(m.start()) + " '" + m.group() + "' in the shovel code (FLOWER only, never a floor scoop)");
            }
        }
        return out;
    }

    private static boolean isShovel(String name) {
        return name.toLowerCase().contains("shovel");
    }
}
