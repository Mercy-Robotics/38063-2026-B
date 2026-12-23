package org.firstinspires.ftc.teamcode.arch;

import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertCaught;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertNoViolations;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertPasses;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.matches;
import static org.junit.Assert.assertFalse;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;

/**
 * Shared main code runs in the Queen Bee APK, the FieldLab APK, and the laptop analyzer, so it is plain Java and
 * deterministic. Two exceptions: {@code PathfinderKernel} times Kinetic's pathfinder, and {@code BenchRunner} reads the clock.
 */
public class SharedPurityTest {
    private static final String SHARED = "org.firstinspires.ftc.shared.";
    private static final String PATHFINDER_KERNEL = "org/firstinspires/ftc/shared/bench/PathfinderKernel.java";
    private static final String BENCH_RUNNER = "org/firstinspires/ftc/shared/bench/BenchRunner.java";
    private static final Pattern FOREIGN = Pattern.compile("(?<![\\w.])(android\\.|androidx\\.|com\\.qualcomm\\."
            + "|org\\.firstinspires\\.ftc\\.(robotcore\\.|ftccommon\\.|teamcode)|com\\.pedropathing\\.|com\\.kinetic\\.)");

    @Test
    public void sharedMainCodeIsPlainJava() {
        List<String> bad = new ArrayList<>();
        for (String module : new String[] {"bench", "fieldmath"}) {
            List<JavaFile> files = SourceScan.javaFiles(
                    new File(SourceScan.repoRoot(), "shared/" + module + "/src/main/java"));
            assertFalse("no code found in shared/" + module, files.isEmpty());
            for (JavaFile f : files) {
                bad.addAll(violations(f));
            }
        }
        assertNoViolations(bad);
    }

    @Test
    public void scannerCatchesEachRule() {
        String rel = "org/firstinspires/ftc/shared/bench/X.java";
        assertCaught(SharedPurityTest::violations, rel, "import android.util.Log;",
                "import com.kinetic.auto.KineticPathfinder;", "Object o = new org.firstinspires.ftc.teamcode.Robot();",
                "long t = System.nanoTime();", "java.util.Map m = new java.util.HashMap();", "Random r = new Random();");
        assertPasses(SharedPurityTest::violations, rel, "import java.util.List;", "import " + SHARED + "bench.TxMix;",
                "double y = StrictMath.sin(1);");
        assertPasses(SharedPurityTest::violations, PATHFINDER_KERNEL, "import com.kinetic.auto.KineticPathfinder;");
        assertCaught(SharedPurityTest::violations, PATHFINDER_KERNEL, "import com.kinetic.Kinetic;");
        assertPasses(SharedPurityTest::violations, BENCH_RUNNER, "long t = System.nanoTime();");
        assertCaught(SharedPurityTest::violations, BENCH_RUNNER, "double y = Math.sin(1);");
    }

    private static List<String> violations(JavaFile f) {
        List<String> out = ArchitectureTest.bannedCalls(f);
        if (f.rel.equals(BENCH_RUNNER)) {
            out.removeIf(v -> v.contains("'System.nanoTime'"));
        }
        out.addAll(matches(f, f.body(), FOREIGN, "in shared code"));
        for (String imp : f.imports()) {
            if (!imp.startsWith("java.") && !imp.startsWith(SHARED)
                    && !(f.rel.equals(PATHFINDER_KERNEL) && imp.startsWith("com.kinetic.auto."))) {
                out.add(f.rel + " imports " + imp);
            }
        }
        return out;
    }
}
