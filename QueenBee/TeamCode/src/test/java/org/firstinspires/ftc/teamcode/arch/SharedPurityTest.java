package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * The shared folders stay plain Java (M2-PLAN.md 3, 3.5): {@code shared/fieldmath} and {@code shared/bench} main code
 * compiles into the Queen Bee APK, the FieldLab APK, and the laptop analyzer, so it imports only {@code java.*} and
 * {@code org.firstinspires.ftc.shared.*}, plus {@code com.kinetic.auto.*} in {@code bench/PathfinderKernel} alone (K7).
 * {@code bench/BenchRunner} is the one {@code System.nanoTime} reader; the other bans of the pure packages
 * ({@link ArchitectureTest#BANNED}: StrictMath for transcendental math so the hub and the laptop compute the same bits,
 * no unseeded random, no hash-order maps, no sleeps) apply to all of it. The scan covers every {@code shared/<x>/src/main}.
 */
public class SharedPurityTest {
    static final String SHARED_PACKAGE = "org.firstinspires.ftc.shared";
    /** The one file (relative to its {@code src/main/java}) that may import {@code com.kinetic.auto}. */
    static final String PATHFINDER_KERNEL = "org/firstinspires/ftc/shared/bench/PathfinderKernel.java";
    /** The one file that may read the clock. */
    static final String BENCH_RUNNER = "org/firstinspires/ftc/shared/bench/BenchRunner.java";

    static final List<String> FOREIGN = Arrays.asList("android.", "androidx.", "com.qualcomm.",
            "org.firstinspires.ftc.robotcore.", "org.firstinspires.ftc.ftccommon.", "org.firstinspires.ftc.teamcode",
            "com.pedropathing.", "com.kinetic.");

    @Test
    public void sharedMainCodeIsPlainJava() {
        List<JavaFile> files = sharedMainFiles();
        assertTrue("no shared main code found under " + new File(SourceScan.repoRoot(), "shared"), files.size() >= 10);
        List<String> bad = new ArrayList<>();
        for (JavaFile f : files) {
            bad.addAll(violations(f));
        }
        if (!bad.isEmpty()) {
            fail("shared purity: " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
    }

    @Test
    public void bothSharedFoldersAreScanned() {
        List<String> modules = new ArrayList<>();
        for (File m : sharedModules()) {
            modules.add(m.getName());
        }
        assertTrue(modules.toString(), modules.containsAll(Arrays.asList("bench", "fieldmath")));
    }

    @Test
    public void scannerCatchesEachRule() {
        assertEquals(0, violations(file("org/firstinspires/ftc/shared/fieldmath/Ok.java",
                "package org.firstinspires.ftc.shared.fieldmath;\nimport java.util.List;\n"
                        + "import org.firstinspires.ftc.shared.bench.TxMix;\nclass Ok { double y = StrictMath.sin(1); }"))
                .size());
        assertEquals(1, violations(file("org/firstinspires/ftc/shared/fieldmath/Bad.java",
                "package org.firstinspires.ftc.shared.fieldmath;\nimport android.util.Log;\nclass Bad {}")).size());
        assertEquals(1, violations(file("org/firstinspires/ftc/shared/bench/Bad.java",
                "package org.firstinspires.ftc.shared.bench;\nimport com.kinetic.auto.KineticPathfinder;\nclass Bad {}"))
                .size());
        assertEquals(0, violations(file(PATHFINDER_KERNEL,
                "package org.firstinspires.ftc.shared.bench;\nimport com.kinetic.auto.KineticPathfinder;\nclass P {}"))
                .size());
        assertEquals(1, violations(file(PATHFINDER_KERNEL,
                "package org.firstinspires.ftc.shared.bench;\nimport com.kinetic.Kinetic;\nclass P {}")).size());
        assertEquals(1, violations(file("org/firstinspires/ftc/shared/bench/Bad.java",
                "package org.firstinspires.ftc.shared.bench;\nclass Bad { Object o = new org.firstinspires.ftc.teamcode"
                        + ".Robot(); }")).size());
        assertEquals(1, violations(file("org/firstinspires/ftc/shared/bench/Bad.java",
                "package org.firstinspires.ftc.shared.bench;\nclass Bad { long t = System.nanoTime(); }")).size());
        assertEquals(0, violations(file(BENCH_RUNNER,
                "package org.firstinspires.ftc.shared.bench;\nclass B { long t = System.nanoTime(); }")).size());
        assertEquals(1, violations(file(BENCH_RUNNER,
                "package org.firstinspires.ftc.shared.bench;\nclass B { double y = Math.sin(1); }")).size());
        assertEquals(1, violations(file("org/firstinspires/ftc/shared/fieldmath/Bad.java",
                "package org.firstinspires.ftc.shared.fieldmath;\nclass Bad { java.util.Map m = new java.util.HashMap(); }"))
                .size());
        assertEquals("package must match the folder", 1, violations(file("org/firstinspires/ftc/shared/fieldmath/Bad.java",
                "package org.firstinspires.ftc.shared.bench;\nclass Bad {}")).size());
        assertEquals(1, violations(file("org/firstinspires/ftc/other/Bad.java",
                "package org.firstinspires.ftc.other;\nclass Bad {}")).size());
        assertFalse(violations(file("org/firstinspires/ftc/shared/fieldmath/Bad.java",
                "package org.firstinspires.ftc.shared.fieldmath;\nimport java.util.Random;\nclass Bad { Random r = new"
                        + " Random(); }")).isEmpty());
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    /** Every rule broken by one shared main file. */
    static List<String> violations(JavaFile f) {
        List<String> out = new ArrayList<>();
        String expectedPkg = f.pkg.replace('/', '.');
        Matcher pm = Pattern.compile("(?m)^\\s*package\\s+([\\w.]+)\\s*;").matcher(f.code);
        String declared = pm.find() ? pm.group(1) : "(none)";
        if (!declared.equals(expectedPkg)) {
            out.add(f.rel + " declares package " + declared + ", expected " + expectedPkg);
        } else if (!declared.equals(SHARED_PACKAGE) && !declared.startsWith(SHARED_PACKAGE + ".")) {
            out.add(f.rel + " is outside " + SHARED_PACKAGE);
        }
        boolean kineticOk = f.rel.equals(PATHFINDER_KERNEL);
        for (String imp : f.imports()) {
            boolean ok = imp.startsWith("java.") || imp.startsWith(SHARED_PACKAGE + ".")
                    || (kineticOk && imp.startsWith("com.kinetic.auto."));
            if (!ok) {
                out.add(f.rel + " imports " + imp + " (shared main code: java.*, " + SHARED_PACKAGE + ".*"
                        + (kineticOk ? ", com.kinetic.auto.*" : "") + " only)");
            }
        }
        String body = f.code.replaceAll("(?m)^\\s*(import|package)\\s[^;]*;", "");
        for (String p : FOREIGN) {
            Matcher m = Pattern.compile("(?<![\\w.])" + Pattern.quote(p)).matcher(body);
            while (m.find()) {
                out.add(f.at(m.start()) + " names " + p + "* by its full name");
            }
        }
        for (String v : ArchitectureTest.bannedCallsIn(f)) {
            if (!(f.rel.equals(BENCH_RUNNER) && v.contains("'System.nanoTime'"))) {
                out.add(v.replace("in a pure package", "in shared code"));
            }
        }
        return out;
    }

    /** {@code code/shared/<module>} folders that have a {@code src/main/java}. */
    static List<File> sharedModules() {
        List<File> out = new ArrayList<>();
        File[] mods = new File(SourceScan.repoRoot(), "shared").listFiles();
        if (mods != null) {
            Arrays.sort(mods);
            for (File m : mods) {
                if (new File(m, "src/main/java").isDirectory()) {
                    out.add(m);
                }
            }
        }
        return out;
    }

    static List<JavaFile> sharedMainFiles() {
        List<JavaFile> out = new ArrayList<>();
        for (File m : sharedModules()) {
            out.addAll(SourceScan.javaFiles(new File(m, "src/main/java")));
        }
        return out;
    }

    private static JavaFile file(String rel, String text) {
        return new JavaFile(rel, text);
    }
}
