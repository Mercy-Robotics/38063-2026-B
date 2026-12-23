package org.firstinspires.ftc.teamcode.arch;

import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertCaught;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertClean;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertNoViolations;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertPasses;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.matches;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * Whole-project rules, checked by a source scan of the team code (never the pinned {@code com/kinetic} copy). Each rule is
 * a function from one file to its violations; the last tests prove each rule catches bad code.
 */
public class ArchitectureTest {
    private static final String ROOT = SourceScan.ROOT_PACKAGE + ".";

    /** No SDK, Android, Pedro, or impure team import, so the sim and replay can run it on the laptop. */
    private static final Set<String> PURE = set("config", "config/generated", "core", "math", "io", "io/replay",
            "localization", "shot", "game", "superstructure", "auto/plan", "auto/routes", "teleop", "logging", "check",
            "world", "perception", "nav/avoid");

    /** Pure except one seam: the Kinetic API in {@code subsystems}, Pedro's bridge and shims in {@code drive}. */
    private static final Set<String> PURE_BUT_ONE_SEAM = set("subsystems", "drive");

    private static final String PEDRO_BRIDGE = "drive/PedroBridge.java";
    private static final Set<String> PEDRO_SHIMS = set(ROOT + "io.hardware.PedroLocalizerShim",
            ROOT + "io.hardware.PedroDrivetrainShim");
    private static final Set<String> PEDRO_MAIN_FILES = set(PEDRO_BRIDGE, "io/hardware/PedroLocalizerShim.java",
            "io/hardware/PedroDrivetrainShim.java");
    private static final Pattern PEDRO = Pattern.compile("\\bcom\\s*\\.\\s*pedropathing\\s*\\.");

    private static final Pattern PLATFORM = Pattern.compile("(?<![\\w.])(com\\.qualcomm\\.|org\\.firstinspires\\.ftc"
            + "\\.robotcore\\.|org\\.firstinspires\\.ftc\\.ftccommon\\.|android\\.|androidx\\.|com\\.pedropathing\\.)");

    /** The {@code com.kinetic} names free of SDK types, clocks, and hub calls. */
    private static final Set<String> PURE_KINETIC = set("com.kinetic.KineticTunable", "com.kinetic.KineticInput",
            "com.kinetic.KineticRoles", "com.kinetic.KineticPoseEstimator");

    /** The one core class that reads the system clock. */
    private static final String MONOTONIC_CLOCK = "core/MonotonicClock.java";
    private static final Pattern WALL_CLOCK = Pattern.compile(
            "\\bSystem\\s*\\.\\s*(nanoTime|currentTimeMillis)\\b|\\bElapsedTime\\b|\\bSystemClock\\b");

    /**
     * What would make replay or the sim differ from the robot: clocks, unseeded random, hash iteration order, and
     * {@code Math} functions whose last bits depend on the platform (use {@code StrictMath}).
     */
    private static final Pattern BANNED = Pattern.compile(WALL_CLOCK.pattern()
            + "|\\bInstant\\s*\\.\\s*now\\b"
            + "|\\bMath\\s*\\.\\s*random\\b"
            + "|\\bnew\\s+(java\\s*\\.\\s*util\\s*\\.\\s*)?Random\\s*\\(\\s*\\)"
            + "|\\b(ThreadLocalRandom|SplittableRandom)\\b"
            + "|\\bThread\\s*\\.\\s*sleep\\b"
            + "|(?:(?<![\\w.])|(?<=java\\.util\\.)|(?<=java\\.util\\.concurrent\\.))"
            + "(HashMap|HashSet|IdentityHashMap|WeakHashMap|Hashtable|ConcurrentHashMap)\\b"
            + "|(?:(?<![\\w.])|(?<=java\\.lang\\.))Math\\s*\\.\\s*"
            + "(sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|exp|expm1|log|log10|log1p|pow|hypot|cbrt)\\s*\\(");

    private static final Pattern DIAGNOSTICS = Pattern.compile("\\bLoopTimer\\b"
            + "|\\.\\s*(txTotal|txOf|txCumulative|txLoops|txListSize|txListKind|txListDevice)\\s*\\(");

    private static final Pattern KINETIC_INPUT = Pattern.compile("\\bKinetic\\s*\\.\\s*"
            + "((number|toggle|chooser|text|button)\\s*\\(|(number|toggle|chooser|text|button|\\*)\\s*;)");

    private static final Pattern NON_SI_NAME = Pattern.compile(
            "\\b(?!(?:SWEEP_IN|ballIn|rmsIn)\\b)" // "in" as a direction or an input, not inches
                    + "(?:[a-z][A-Za-z0-9]*(In|Deg)(PerSec|PerS)?|[A-Z][A-Z0-9_]*_(IN|DEG)(_PER_SEC)?)\\b");

    /** Bench kernels, the laptop analyzer, and its writer: file I/O and allocation, for FieldLab, tests, and the laptop. */
    private static final Pattern LAPTOP_ONLY = Pattern.compile(
            "\\borg\\.firstinspires\\.ftc\\.shared\\.(bench|fieldmath\\.analyze|fieldmath\\.FieldLabWriter)\\b");

    /** {@code com.kinetic.core} is Kinetic-internal, and Queen Bee runs its own AUTO. */
    private static final Pattern FORBIDDEN_KINETIC = Pattern.compile(
            "\\bcom\\s*\\.\\s*kinetic\\s*\\.\\s*core\\b|\\bKineticAuto\\b");

    @Test
    public void purePackagesStayPure() {
        assertClean(ArchitectureTest::impureUses);
    }

    @Test
    public void pureCodeIsDeterministic() {
        assertClean(f -> isPure(f) || PURE_BUT_ONE_SEAM.contains(f.pkg) ? bannedCalls(f) : none());
    }

    @Test
    public void sdkHardwareOnlyInHardwareAndOpModes() {
        assertClean(ArchitectureTest::sdkHardware);
    }

    @Test
    public void generatedCodeIsPlainJava() {
        assertClean(f -> f.pkg.equals("config/generated")
                ? matches(f, f.code, Pattern.compile("(?m)^\\s*import (?!java\\.)"), "(java.* only)") : none());
    }

    @Test
    public void noKineticInternalsAndNoKineticAuto() {
        assertClean(f -> matches(f, f.code, FORBIDDEN_KINETIC, "(never in team code)"));
    }

    @Test
    public void kineticInputsOnlyInTuning() {
        assertClean(ArchitectureTest::kineticInputs);
    }

    @Test
    public void siNamesInTheMathPackages() {
        assertClean(ArchitectureTest::nonSiNames);
    }

    @Test
    public void pedroOnlyBehindItsSeam() {
        assertClean(f -> pedroUses(f, false));
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.javaFiles(SourceScan.teamTestDir())) {
            bad.addAll(pedroUses(f, true));
        }
        assertNoViolations(bad);
    }

    @Test
    public void theLoopClockIsTheOnlyClock() {
        assertClean(ArchitectureTest::wallClock);
    }

    @Test
    public void diagnosticsNeverDecide() {
        assertClean(ArchitectureTest::diagnosticsReads);
    }

    @Test
    public void laptopCodeStaysOutOfTheRobot() {
        assertClean(ArchitectureTest::laptopOnlyUses);
    }

    /** Every IO interface has a hardware, a sim, and a replay version. */
    @Test
    public void everyIoHasHardwareSimAndReplay() {
        List<JavaFile> main = SourceScan.teamMainFiles();
        Set<String> mainFiles = new HashSet<>();
        StringBuilder replay = new StringBuilder();
        for (JavaFile f : main) {
            mainFiles.add(f.rel);
            if (f.pkg.equals("io/replay")) {
                replay.append(f.code);
            }
        }
        Set<String> simClasses = new HashSet<>();
        for (JavaFile f : SourceScan.javaFiles(new File(SourceScan.teamTestDir(), "sim"))) {
            simClasses.add(f.name);
        }
        List<String> bad = new ArrayList<>();
        for (JavaFile f : main) {
            if (!f.pkg.equals("io") || !f.name.matches("[A-Z]\\w*IO")) {
                continue;
            }
            if (!mainFiles.contains("io/hardware/" + f.name + "Hardware.java")) {
                bad.add(f.rel + " has no io/hardware/" + f.name + "Hardware");
            }
            if (!simClasses.contains(f.name + "Sim")) {
                bad.add(f.rel + " has no " + f.name + "Sim under the test sim/ package");
            }
            if (!Pattern.compile("\\b" + f.name + "\\b").matcher(replay).find()) {
                bad.add(f.rel + " is not named in io/replay");
            }
        }
        assertNoViolations(bad);
    }

    // The rules catch bad code.

    @Test
    public void purityRuleCatchesBadCode() {
        assertCaught(ArchitectureTest::impureUses, "shot/Bad.java", "import android.util.Log;",
                "Object a = (com.qualcomm.robotcore.hardware.DcMotor) x;", "import com.kinetic.Kinetic;",
                "import com.kinetic.KineticMechanismControl;",
                "import " + ROOT + "io.hardware.Devices;", "import static " + ROOT + "kinetic.KineticSetup.once;",
                "import " + ROOT + "telemetry.Topics;", "import " + ROOT + "auto.exec.RouteRunner;",
                "import " + ROOT + "Robot;", "import " + ROOT + "io.hardware.PedroLocalizerShim;");
        assertCaught(ArchitectureTest::impureUses, "drive/Bad.java", "import com.pedropathing.follower.Follower;",
                "import com.kinetic.KineticMechanismControl;");
        assertCaught(ArchitectureTest::impureUses, "RobotState.java", "import com.qualcomm.robotcore.hardware.Gamepad;");
        assertPasses(ArchitectureTest::impureUses, "shot/Ok.java", "import " + ROOT + "subsystems.TurretWrap;",
                "import " + ROOT + "RobotState;", "import " + ROOT + "config.QbTuning.Shooter;",
                "import " + ROOT + "config.generated.QbConfig;", "import com.kinetic.KineticTunable;",
                "// import android.util.Log;");
        assertPasses(ArchitectureTest::impureUses, PEDRO_BRIDGE, "import com.pedropathing.follower.Follower;",
                "import " + ROOT + "io.hardware.PedroLocalizerShim;");
        assertPasses(ArchitectureTest::impureUses, "subsystems/Ok.java", "import com.kinetic.KineticMechanismControl;");
        assertPasses(ArchitectureTest::impureUses, "core/KineticPort.java", "import com.kinetic.KineticMechanismControl;");
        assertPasses(ArchitectureTest::impureUses, "opmodes/Ok.java", "import com.qualcomm.robotcore.hardware.DcMotor;");
    }

    @Test
    public void determinismRuleCatchesEachBannedCall() {
        assertCaught(ArchitectureTest::bannedCalls, "math/Bad.java",
                "long t = System.nanoTime();", "long t = System.currentTimeMillis();", "ElapsedTime t;",
                "long t = SystemClock.uptimeMillis();", "Instant t = Instant.now();", "Thread.sleep(5);",
                "double r = Math.random();", "Random r = new Random();", "Random r = new java.util.Random();",
                "int r = ThreadLocalRandom.current().nextInt();", "SplittableRandom r;",
                "Map<A, B> m = new HashMap<>();", "Set<A> s = new HashSet<>();", "Map<A, B> m = new java.util.HashMap<>();",
                "Map<A, B> m = new ConcurrentHashMap<>();", "Map<A, B> m = new IdentityHashMap<>();",
                "Map<A, B> m = new Hashtable<>();", "Map<A, B> m = new java.util.concurrent.ConcurrentHashMap<>();",
                "double y = Math.sin(x);", "double y = Math.atan2(a, b);", "double y = Math.pow(a, 2);",
                "double y = Math.hypot(a, b);", "double y = java.lang.Math.sin(x);", "double y = Math.log1p(x);");
        assertPasses(ArchitectureTest::bannedCalls, "math/Ok.java",
                "double y = StrictMath.sin(x);", "double y = java.lang.StrictMath.sin(x);", "double y = Math.sqrt(x);",
                "double y = Math.abs(x);", "double y = Math.toRadians(x);", "Random r = new Random(42);",
                "Map<A, B> m = new LinkedHashMap<>();", "Map<A, B> m = new java.util.LinkedHashMap<>();",
                "// Math.sin(x) in a comment", "String s = \"System.nanoTime()\";");
        assertPasses(ArchitectureTest::bannedCalls, MONOTONIC_CLOCK, "long t = System.nanoTime();");
    }

    @Test
    public void theOtherRulesCatchBadCode() {
        assertCaught(ArchitectureTest::sdkHardware, "telemetry/Bad.java", "import com.qualcomm.robotcore.hardware.DcMotor;",
                "Object b = (com.qualcomm.robotcore.hardware.Servo) y;");
        assertPasses(ArchitectureTest::sdkHardware, "io/hardware/Ok.java",
                "import com.qualcomm.robotcore.hardware.DcMotor;");

        assertCaught(ArchitectureTest::kineticInputs, "check/Bad.java", "import static com.kinetic.Kinetic.number;",
                "double x = Kinetic.toggle(\"a\", false);");
        assertPasses(ArchitectureTest::kineticInputs, "check/Ok.java", "import com.kinetic.KineticTunable;");
        assertPasses(ArchitectureTest::kineticInputs, "opmodes/tuning/Ok.java", "Kinetic.number(\"a\", 1);");

        assertCaught(ArchitectureTest::nonSiNames, "shot/Bad.java", "double rangeIn = 3;", "double turretDeg = 3;",
                "static final double MAX_RANGE_IN = 3;", "enum Shovel { STOW, REACH_IN }");
        assertPasses(ArchitectureTest::nonSiNames, "shot/Ok.java", "double rangeM = 3; double turretRad = 1; int index = 0;",
                "enum Shovel { STOW, SWEEP_IN }");

        assertCaught(f -> pedroUses(f, false), "io/hardware/Bad.java", "import com.pedropathing.geometry.Pose;",
                "com.pedropathing.geometry.Pose p;");
        assertPasses(f -> pedroUses(f, false), PEDRO_BRIDGE, "import com.pedropathing.follower.Follower;");
        assertCaught(f -> pedroUses(f, true), "auto/Bad.java", "import com.pedropathing.geometry.Pose;");
        assertPasses(f -> pedroUses(f, true), "sim/world/Ok.java", "import com.pedropathing.geometry.Pose;");

        assertCaught(ArchitectureTest::wallClock, "subsystems/Bad.java", "long t = System.nanoTime();",
                "ElapsedTime t = new ElapsedTime();", "long t = SystemClock.uptimeMillis();");
        assertCaught(ArchitectureTest::wallClock, "logging/LogWriter.java", "long t = System.currentTimeMillis();");
        assertPasses(ArchitectureTest::wallClock, MONOTONIC_CLOCK, "long t = System.nanoTime();");
        assertPasses(ArchitectureTest::wallClock, "io/hardware/HubIOHardware.java", "long t = System.nanoTime();");

        assertCaught(ArchitectureTest::diagnosticsReads, "superstructure/Bad.java", "LoopTimer t;", "int n = tx.txTotal();",
                "int n = tx.txOf(TxKind.BULK);");
        assertPasses(ArchitectureTest::diagnosticsReads, "io/hardware/Ok.java", "tx.add(TxKind.BULK);");
        assertPasses(ArchitectureTest::diagnosticsReads, "Robot.java", "LoopTimer t; int n = tx.txTotal();");

        String shared = "org.firstinspires.ftc.shared.";
        assertCaught(ArchitectureTest::laptopOnlyUses, "check/Bad.java", "import " + shared + "bench.TxMix;",
                "import static " + shared + "bench.TxMix.QUIET;", "Object k = new " + shared + "bench.K1Rk4Flight();",
                "import " + shared + "fieldmath.analyze.Fl02Analyzer;", "import " + shared + "fieldmath.FieldLabWriter;");
        assertPasses(ArchitectureTest::laptopOnlyUses, "check/Ok.java", "import " + shared + "fieldmath.Stats;",
                "// " + shared + "bench in a comment");
    }

    @Test
    public void theStripperKeepsLengthAndLines() {
        String s = "a /* x\ny */ b // c\n\"d\\\"e\" 'f' g";
        String code = SourceScan.stripCommentsAndStrings(s);
        assertEquals(s.length(), code.length());
        assertEquals(s.indexOf('\n'), code.indexOf('\n'));
        assertTrue(code.contains("b"));
        assertTrue(code.endsWith("g"));
        assertFalse(code.contains("x") || code.contains("c") || code.contains("d") || code.contains("f"));
    }

    // The rules.

    /** The root {@code RobotState} is what pure steps read and fill, so it is held to the same rules. */
    private static boolean isPure(JavaFile f) {
        return PURE.contains(f.pkg) || f.rel.equals("RobotState.java");
    }

    private static List<String> impureUses(JavaFile f) {
        boolean seam = PURE_BUT_ONE_SEAM.contains(f.pkg);
        if (!isPure(f) && !seam) {
            return none();
        }
        List<String> out = matches(f, f.body(), PLATFORM, "in a pure package");
        for (String imp : f.imports()) {
            boolean ok = true;
            if (PLATFORM.matcher(imp).lookingAt()) {
                ok = f.rel.equals(PEDRO_BRIDGE) && imp.startsWith("com.pedropathing.");
            } else if (imp.startsWith("com.kinetic.")) {
                ok = PURE_KINETIC.contains(imp) || f.pkg.equals("subsystems")
                        || f.rel.equals("core/KineticPort.java") && imp.equals("com.kinetic.KineticMechanismControl");
            } else if (imp.startsWith(ROOT)) {
                String pkg = teamPackage(imp.substring(ROOT.length()));
                ok = PURE.contains(pkg) || PURE_BUT_ONE_SEAM.contains(pkg) || imp.equals(ROOT + "RobotState")
                        || seam && PEDRO_SHIMS.contains(imp);
            }
            if (!ok) {
                out.add(f.rel + " (pure) imports " + imp);
            }
        }
        return out;
    }

    /** The package path of a team name: the segments before the first capitalized one. */
    private static String teamPackage(String name) {
        return name.replaceFirst("\\.?([A-Z*].*)?$", "").replace('.', '/');
    }

    static List<String> bannedCalls(JavaFile f) {
        List<String> out = matches(f, f.code, BANNED,
                "is banned here (use StrictMath, the loop clock, or a seeded random)");
        if (f.rel.equals(MONOTONIC_CLOCK)) {
            out.removeIf(v -> v.contains("'System.nanoTime'"));
        }
        return out;
    }

    private static List<String> sdkHardware(JavaFile f) {
        boolean allowed = f.pkg.equals("io/hardware") || f.pkg.startsWith("opmodes");
        return allowed ? none() : matches(f, f.code, Pattern.compile("com\\.qualcomm\\.robotcore\\.hardware\\."),
                "(only io/hardware and opmodes may)");
    }

    /** Dashboard inputs must never reach a match path. */
    private static List<String> kineticInputs(JavaFile f) {
        boolean allowed = f.pkg.equals("opmodes/tuning") || f.pkg.equals("opmodes/beta");
        return allowed ? none() : matches(f, f.code, KINETIC_INPUT, "(only opmodes/tuning and opmodes/beta may)");
    }

    private static List<String> nonSiNames(JavaFile f) {
        boolean si = f.pkg.equals("localization") || f.pkg.equals("shot") || f.pkg.equals("superstructure");
        return si ? matches(f, f.code, NON_SI_NAME, "is not an SI name") : none();
    }

    private static List<String> pedroUses(JavaFile f, boolean test) {
        boolean allowed = test ? f.rel.startsWith("sim/") || f.rel.startsWith("drive/") : PEDRO_MAIN_FILES.contains(f.rel);
        return allowed ? none() : matches(f, f.code, PEDRO,
                "(only the drive bridge, its two shims, and the sim and drive tests may)");
    }

    private static List<String> wallClock(JavaFile f) {
        boolean allowed = f.rel.equals(MONOTONIC_CLOCK) || f.pkg.equals("io/hardware")
                || f.rel.equals("logging/LogWriterThread.java");
        return allowed ? none() : matches(f, f.code, WALL_CLOCK, "(the loop clock comes from core/Clock)");
    }

    /** A decision that needs a timing value reads the logged {@code TimingInputs}, or replay would differ. */
    private static List<String> diagnosticsReads(JavaFile f) {
        boolean allowed = f.rel.equals("Robot.java") || f.rel.startsWith("telemetry/") || f.rel.startsWith("logging/")
                || f.rel.equals("core/LoopTimer.java") || f.rel.equals("core/TxCounter.java");
        return allowed ? none() : matches(f, f.code, DIAGNOSTICS, "(only Robot, telemetry, and logging may)");
    }

    private static List<String> laptopOnlyUses(JavaFile f) {
        return matches(f, f.code, LAPTOP_ONLY, "(for FieldLab, the laptop, and tests only)");
    }

    private static List<String> none() {
        return new ArrayList<>();
    }

    private static Set<String> set(String... names) {
        return new HashSet<>(Arrays.asList(names));
    }
}
