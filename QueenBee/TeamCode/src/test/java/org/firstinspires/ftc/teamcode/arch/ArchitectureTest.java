package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.util.HashSet;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * Whole-project rules, M0 rule set. A source scan over the team main
 * code under {@code org/firstinspires/ftc/teamcode/**}; the pinned {@code com/kinetic} copy is never scanned. Comments and
 * string literals are blanked before a scan, so a rule word in a comment never fails a build. Each failure names the file
 * and line.
 * <p>
 * Package marks: {@code pure} = no FTC SDK, Android, or Pedro import ({@code com.kinetic} annotations
 * allowed); {@code pure*} = pure except one named seam ({@code subsystems}: the public Kinetic API; {@code drive}: Pedro
 * only in {@code drive/PedroBridge}). The clock, random, hash-iteration, and transcendental-math bans apply to both.
 */
public class ArchitectureTest {
    /** Every package of the tree ("" is the root package). */
    static final Set<String> KNOWN_PACKAGES = new LinkedHashSet<>(Arrays.asList(
            "", "config", "config/generated", "core", "math", "io", "io/hardware", "io/replay", "subsystems",
            "localization", "shot", "game", "superstructure", "drive", "auto/plan", "auto/routes", "auto/exec",
            "auto/paths", "teleop", "telemetry", "kinetic", "kinetic/gaps", "kinetic/beta", "logging", "check",
            "opmodes", "opmodes/tuning", "opmodes/beta",
            "world", "perception", "nav", "nav/avoid", "autonomy"));

    /** Pure packages. */
    static final Set<String> PURE = new LinkedHashSet<>(Arrays.asList(
            "config", "config/generated", "core", "math", "io", "io/replay", "localization", "shot", "game",
            "superstructure", "auto/plan", "auto/routes", "teleop", "logging", "check",
            "world", "perception", "nav/avoid"));

    /** Pure-with-one-seam packages. */
    static final Set<String> PURE_STAR = new LinkedHashSet<>(Arrays.asList("subsystems", "drive"));

    /** The one class allowed to import Pedro in {@code drive}. */
    static final String PEDRO_BRIDGE = "drive/PedroBridge.java";

    /** Import prefixes no pure package may use. */
    static final List<String> PLATFORM_PREFIXES = Arrays.asList(
            "com.qualcomm.", "org.firstinspires.ftc.robotcore.", "org.firstinspires.ftc.ftccommon.", "android.",
            "androidx.", "com.pedropathing.");

    /**
     * {@code com.kinetic} names a pure package may import: public annotations and pure math only. Grow this list by review
     * (each entry must be free of SDK and Android types); the facade {@code com.kinetic.Kinetic} is never pure.
     */
    static final Set<String> PURE_KINETIC = new LinkedHashSet<>(Arrays.asList(
            "com.kinetic.KineticTunable", "com.kinetic.KineticInput", "com.kinetic.KineticRoles",
            // Pure com.kinetic math with no clock and no hub calls; its send() runs only
            // through core/KineticPort.estimator from step 15.
            "com.kinetic.KineticPoseEstimator"));

    /**
     * File-scoped {@code com.kinetic} seams in a pure package: {@code core/KineticPort} names
     * {@code KineticMechanismControl} as its factory's return type, so subsystems get their controller through the port
     * (live: Kinetic's registry; tests and sim: a plain one). No other pure file may name it: its {@code update} without a
     * time step reads Kinetic's auto clock, so pure loop code reaches it only through the {@code subsystems} seam.
     */
    static final Map<String, Set<String>> PURE_FILE_KINETIC = Collections.singletonMap(
            "core/KineticPort.java", Collections.singleton("com.kinetic.KineticMechanismControl"));

    /**
     * Root-package classes a pure package may import: {@code RobotState}, the per-loop shared state
     * the step sources ({@code RequestSource}, {@code SuperStep}) read and fill. {@link #robotStateIsPure} keeps it pure,
     * so purity still holds transitively.
     */
    static final Set<String> PURE_ROOT_IMPORTS = Collections.singleton(SourceScan.ROOT_PACKAGE + ".RobotState");

    /**
     * Names the SI rule would read as a unit but are not one: each a state name, with its reason.
     * {@code SWEEP_IN} is the shovel v2 state that swings the bail back in (not inches).
     */
    static final Set<String> SI_NAME_EXCEPTIONS = Collections.singleton("SWEEP_IN");

    /** Main files that may import Pedro: the drive bridge and the two hardware shims. */
    static final Set<String> PEDRO_MAIN_FILES = new LinkedHashSet<>(Arrays.asList(
            PEDRO_BRIDGE, "io/hardware/PedroLocalizerShim.java", "io/hardware/PedroDrivetrainShim.java"));

    /**
     * The team imports a {@code pure*} package may take from an impure team package: the
     * two Pedro shims ({@code drive/PedroBridge} owns them) and the root {@code RobotState} view every drive step reads.
     */
    static final Set<String> PURE_STAR_TEAM_IMPORTS = new LinkedHashSet<>(Arrays.asList(
            SourceScan.ROOT_PACKAGE + ".RobotState",
            SourceScan.ROOT_PACKAGE + ".io.hardware.PedroLocalizerShim",
            SourceScan.ROOT_PACKAGE + ".io.hardware.PedroDrivetrainShim"));

    /** Test packages (and their subpackages) that may import Pedro: the sim and the drive tests. */
    static final List<String> PEDRO_TEST_PACKAGES = Arrays.asList("sim", "drive");

    /** The one core class that reads the system clock (it implements core/Clock and core/NanoSource). */
    static final String MONOTONIC_CLOCK = "core/MonotonicClock.java";

    /** Wall-clock reads: only the monotonic clock, the hardware IOs, and the log writer thread. */
    static final Pattern WALL_CLOCK = Pattern.compile(
            "\\bSystem\\s*\\.\\s*(nanoTime|currentTimeMillis)\\b|\\bElapsedTime\\b|\\bSystemClock\\b");

    /** Files and package prefixes WALL_CLOCK skips. */
    static final List<String> WALL_CLOCK_ALLOWED = Arrays.asList(
            MONOTONIC_CLOCK, "io/hardware/", "logging/LogWriterThread.java");

    /**
     * Diagnostics readers: {@code LoopTimer} and the {@code TxCounter} reader methods only in {@code Robot},
     * {@code telemetry}, {@code logging}, and the two classes themselves; a decision that needs a timing value reads the
     * logged {@code TimingInputs}.
     */
    static final List<String> DIAGNOSTICS_READERS = Arrays.asList(
            "Robot.java", "telemetry/", "logging/", "core/LoopTimer.java", "core/TxCounter.java");

    static final Pattern LOOP_TIMER_USE = Pattern.compile("\\bLoopTimer\\b");
    static final Pattern TX_READER_USE = Pattern.compile(
            "\\.\\s*(txTotal|txOf|txCumulative|txLoops|txListSize|txListKind|txListDevice)\\s*\\(");

    /** Packages where SDK hardware classes may be imported. */
    static final Set<String> SDK_HARDWARE_PACKAGES = new LinkedHashSet<>(Arrays.asList(
            "io/hardware", "opmodes", "opmodes/tuning", "opmodes/beta"));

    /** Packages where Kinetic dashboard inputs may be read (never in a match path). */
    static final Set<String> KINETIC_INPUT_PACKAGES = new LinkedHashSet<>(Arrays.asList("opmodes/tuning", "opmodes/beta"));

    /** Packages under the SI unit-name rule. */
    static final Set<String> SI_PACKAGES = new LinkedHashSet<>(Arrays.asList("localization", "shot", "superstructure"));

    /**
     * Banned calls in pure and pure* packages (StrictMath, a test clock, seeded random, no hash
     * iteration order). A full {@code java.util.} or {@code java.lang.} name is caught too.
     */
    static final Pattern BANNED = Pattern.compile(
            "\\bSystem\\s*\\.\\s*(nanoTime|currentTimeMillis)\\b"
                    + "|\\bElapsedTime\\b"
                    + "|\\bSystemClock\\b"
                    + "|\\bInstant\\s*\\.\\s*now\\b"
                    + "|\\bMath\\s*\\.\\s*random\\b"
                    + "|\\bnew\\s+(java\\s*\\.\\s*util\\s*\\.\\s*)?Random\\s*\\(\\s*\\)"
                    + "|\\b(ThreadLocalRandom|SplittableRandom)\\b"
                    + "|\\bThread\\s*\\.\\s*sleep\\b"
                    + "|(?:(?<![\\w.])|(?<=java\\.util\\.)|(?<=java\\.util\\.concurrent\\.))"
                    + "(HashMap|HashSet|IdentityHashMap|WeakHashMap|Hashtable|ConcurrentHashMap)\\b"
                    + "|(?:(?<![\\w.])|(?<=java\\.lang\\.))Math\\s*\\.\\s*"
                    + "(sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|exp|expm1|log|log10|log1p|pow|hypot|cbrt)\\s*\\(");

    /** Unit names the SI rule refuses: camelCase {@code ...In}/{@code ...Deg} and SCREAMING {@code ..._IN}/{@code ..._DEG}. */
    static final Pattern NON_SI_NAME = Pattern.compile(
            "\\b[a-z][A-Za-z0-9]*(In|Deg)(PerSec|PerS)?\\b|\\b[A-Z][A-Z0-9_]*_(IN|DEG)(_PER_SEC)?\\b");

    /**
     * The FieldLab bench kernels and mixes: test and FieldLab code only; no team main-code class uses
     * them (they are in the APK for {@code QbHubBenchmark}, , which revisits this rule).
     */
    static final String SHARED_BENCH = "org.firstinspires.ftc.shared.bench";
    /**
     * The laptop analyzer and the {@code fieldlab.json} writer: file I/O, allocation, and
     * {@code System.exit}; test and laptop code only (reads FieldLab values through {@code FieldLabData} in tests).
     */
    static final String SHARED_ANALYZE = "org.firstinspires.ftc.shared.fieldmath.analyze";
    static final String SHARED_WRITER = "org.firstinspires.ftc.shared.fieldmath.FieldLabWriter";
    static final String[] SHARED_TEST_ONLY = {SHARED_BENCH, SHARED_ANALYZE, SHARED_WRITER};

    /** Classes that keep their inch and degree names (not yet adapted to SI). */
    private static final Set<String> NON_SI_FILES = new HashSet<>(Arrays.asList(
            "auto/exec/AutoActions.java",
            "auto/exec/RoutePicker.java",
            "auto/exec/RouteRunner.java",
            "auto/routes/AutoRoute.java",
            "auto/routes/IntakeSource.java",
            "auto/routes/RouteCatalog.java",
            "auto/routes/Step.java",
            "auto/routes/StepKind.java",
            "config/Bindings.java",
            "config/Button.java",
            "config/QbTuning.java",
            "config/Topics.java",
            "core/EdgeButton.java",
            "core/SoftLimits.java",
            "drive/AccelCaps.java",
            "drive/GoToPose.java",
            "drive/MecanumMath.java",
            "game/Alliance.java",
            "game/BallType.java",
            "game/FieldPoints.java",
            "game/MatchClock.java",
            "game/TagMap.java",
            "io/TagObservation.java",
            "io/hardware/AxonFeedback.java",
            "io/hardware/GamepadIOHardware.java",
            "io/hardware/HardwareParts.java",
            "kinetic/KineticSetup.java",
            "localization/CameraChain.java",
            "localization/ContactAnchors.java",
            "localization/DriftMeter.java",
            "localization/OdomHistory.java",
            "localization/RangeLayer.java",
            "localization/TagBearingFix.java",
            "localization/TagUpdate.java",
            "localization/WallUpdate.java",
            "math/Angles.java",
            "math/HysteresisEdge.java",
            "math/Median.java",
            "math/Point2.java",
            "math/Pose2.java",
            "shot/FireGate.java",
            "subsystems/ColorClassifier.java",
            "subsystems/FlywheelSpeed.java",
            "subsystems/Indexer.java",
            "subsystems/Intake.java",
            "subsystems/LedPattern.java",
            "subsystems/TurretWrap.java",
            "superstructure/FireMachine.java",
            "superstructure/IndexMachine.java",
            "superstructure/LiftMachine.java",
            "superstructure/PassMeter.java",
            "superstructure/TurretRehome.java",
            "superstructure/TurretZero.java",
            "telemetry/Publisher.java"));
    private static final Pattern KINETIC_INPUT = Pattern.compile(
            "\\bKinetic\\s*\\.\\s*(number|toggle|chooser|text|button)\\s*\\("
                    + "|\\bimport\\s+static\\s+com\\s*\\.\\s*kinetic\\s*\\.\\s*Kinetic\\s*\\.\\s*(number|toggle|chooser|text|button|\\*)");

    // ---------------------------------------------------------------------------------------------------------- rules

    /**
     * The pure com.kinetic list is exactly the annotations plus the pose estimator (pure math, no clock, no hub
     * calls; its send() runs only through core/KineticPort.estimator), and localization stays pure and SI.
     */
    @Test
    public void pureKineticListIsReviewed() {
        assertEquals(new LinkedHashSet<>(Arrays.asList("com.kinetic.KineticTunable", "com.kinetic.KineticInput",
                "com.kinetic.KineticRoles", "com.kinetic.KineticPoseEstimator")), PURE_KINETIC);
        assertTrue(PURE.contains("localization"));
        assertTrue(PURE.contains("game"));
        assertTrue(SI_PACKAGES.contains("localization"));
    }

    @Test
    public void knownPackagesOnly() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!KNOWN_PACKAGES.contains(f.pkg)) {
                bad.add(f.rel + " is in package '" + f.pkg + "', not in the ARCHITECTURE.md 4 tree");
            }
            if (f.pkg.equals("queenbee") || f.pkg.startsWith("queenbee/")) {
                bad.add(f.rel + " is under the retired queenbee package");
            }
            String declared = declaredPackage(f);
            String expected = SourceScan.ROOT_PACKAGE + (f.pkg.isEmpty() ? "" : "." + f.pkg.replace('/', '.'));
            if (!expected.equals(declared)) {
                bad.add(f.rel + " declares package " + declared + ", expected " + expected);
            }
        }
        assertNoViolations("knownPackagesOnly", bad);
    }

    @Test
    public void pureImports() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!PURE.contains(f.pkg)) {
                continue;
            }
            for (String imp : f.imports()) {
                if (startsWithAny(imp, PLATFORM_PREFIXES)) {
                    bad.add(f.rel + " (pure) imports " + imp);
                } else if (imp.startsWith("com.kinetic.") && !PURE_KINETIC.contains(imp)
                        && !PURE_FILE_KINETIC.getOrDefault(f.rel, Collections.<String>emptySet()).contains(imp)) {
                    bad.add(f.rel + " (pure) imports " + imp + " (only " + PURE_KINETIC + " allowed)");
                }
            }
            bad.addAll(fullyQualifiedPlatformUses(f));
            bad.addAll(impureTeamImportsIn(f));
        }
        assertNoViolations("pureImports", bad);
    }

    /**
     * The root {@code RobotState} that pure packages may import is itself pure: no platform or impure Kinetic import,
     * no full platform name, and only pure (or pure*) team packages, so a pure package reading it stays pure transitively.
     */
    @Test
    public void robotStateIsPure() {
        List<String> bad = new ArrayList<>();
        boolean found = false;
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!f.rel.equals("RobotState.java")) {
                continue;
            }
            found = true;
            for (String imp : f.imports()) {
                if (startsWithAny(imp, PLATFORM_PREFIXES)) {
                    bad.add(f.rel + " imports " + imp);
                } else if (imp.startsWith("com.kinetic.") && !PURE_KINETIC.contains(imp)) {
                    bad.add(f.rel + " imports " + imp + " (only " + PURE_KINETIC + " allowed)");
                }
            }
            bad.addAll(fullyQualifiedPlatformUses(f));
            bad.addAll(impureTeamImportsIn(f));
        }
        assertTrue("RobotState.java not found", found);
        assertNoViolations("robotStateIsPure", bad);
    }

    /** The two M5 purity seams stay exactly as reviewed, and no package mark moved. */
    @Test
    public void m5PuritySeamsAreReviewed() {
        assertEquals(Collections.singletonMap("core/KineticPort.java",
                Collections.singleton("com.kinetic.KineticMechanismControl")), PURE_FILE_KINETIC);
        assertEquals(Collections.singleton(SourceScan.ROOT_PACKAGE + ".RobotState"), PURE_ROOT_IMPORTS);
        assertEquals(Collections.singleton("SWEEP_IN"), SI_NAME_EXCEPTIONS);
        assertTrue(PURE.contains("superstructure"));
        assertTrue(PURE.contains("teleop"));
        assertTrue(PURE.contains("check"));
        assertTrue(PURE.contains("core"));
        assertTrue(SI_PACKAGES.contains("superstructure"));
    }

    @Test
    public void pureStarSeams() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!PURE_STAR.contains(f.pkg)) {
                continue;
            }
            for (String imp : f.imports()) {
                boolean pedro = imp.startsWith("com.pedropathing.");
                if (f.pkg.equals("drive") && pedro && f.rel.equals(PEDRO_BRIDGE)) {
                    continue;
                }
                if (startsWithAny(imp, PLATFORM_PREFIXES)) {
                    bad.add(f.rel + " (pure*) imports " + imp
                            + (pedro ? " (Pedro only in " + PEDRO_BRIDGE + ")" : ""));
                } else if (f.pkg.equals("drive") && imp.startsWith("com.kinetic.") && !PURE_KINETIC.contains(imp)) {
                    bad.add(f.rel + " (drive) imports " + imp + " (Kinetic calls belong in subsystems or telemetry)");
                }
            }
            bad.addAll(fullyQualifiedPlatformUses(f));
            for (String b : impureTeamImportsIn(f)) {
                boolean allowed = false;
                for (String ok : PURE_STAR_TEAM_IMPORTS) {
                    allowed |= b.contains(" imports " + ok + " ");
                }
                if (!allowed) {
                    bad.add(b.replace("(pure)", "(pure*)"));
                }
            }
        }
        assertNoViolations("pureStarSeams", bad);
    }

    @Test
    public void sdkHardwareOnlyInHardwareAndOpModes() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (SDK_HARDWARE_PACKAGES.contains(f.pkg)) {
                continue;
            }
            for (String imp : f.imports()) {
                if (imp.startsWith("com.qualcomm.robotcore.hardware.")) {
                    bad.add(f.rel + " imports SDK hardware " + imp + " (only io/hardware and opmodes may)");
                }
            }
            bad.addAll(sdkHardwareFullNamesIn(f));
        }
        assertNoViolations("sdkHardwareOnlyInHardwareAndOpModes", bad);
    }

    @Test
    public void generatedIsPlain() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!f.pkg.equals("config/generated")) {
                continue;
            }
            for (String imp : f.imports()) {
                if (!imp.startsWith("java.")) {
                    bad.add(f.rel + " (generated) imports " + imp + " (java.* only)");
                }
            }
        }
        assertNoViolations("generatedIsPlain", bad);
    }

    @Test
    public void coreInternal() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            Matcher m = Pattern.compile("\\bcom\\s*\\.\\s*kinetic\\s*\\.\\s*core\\b").matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " uses com.kinetic.core (Kinetic-internal; only the test-side sim/KineticSimHost may)");
            }
        }
        assertNoViolations("coreInternal", bad);
    }

    @Test
    public void kineticAuto() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            Matcher m = Pattern.compile("\\bKineticAuto\\b").matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " references KineticAuto (Queen Bee runs its own AUTO; ARCHITECTURE.md 11.1)");
            }
        }
        assertNoViolations("kineticAuto", bad);
    }

    @Test
    public void kineticInputsOnlyInTuning() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (KINETIC_INPUT_PACKAGES.contains(f.pkg)) {
                continue;
            }
            bad.addAll(kineticInputsIn(f));
        }
        assertNoViolations("kineticInputsOnlyInTuning", bad);
    }

    @Test
    public void bannedCalls() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (PURE.contains(f.pkg) || PURE_STAR.contains(f.pkg)) {
                for (String v : bannedCallsIn(f)) {
                    // core/MonotonicClock is the one clock source in core
                    if (!(f.rel.equals(MONOTONIC_CLOCK) && v.contains("'System.nanoTime'"))) {
                        bad.add(v);
                    }
                }
            }
        }
        assertNoViolations("bannedCalls", bad);
    }

    @Test
    public void unitNames() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (SI_PACKAGES.contains(f.pkg)) {
                bad.addAll(nonSiNamesIn(f));
            }
        }
        assertNoViolations("unitNames", bad);
    }

    @Test
    public void ioTriplets() {
        List<String> bad = new ArrayList<>();
        File testDir = SourceScan.teamTestDir();
        List<JavaFile> main = SourceScan.teamMainFiles();
        List<JavaFile> sim = SourceScan.javaFiles(new File(testDir, "sim"));
        for (JavaFile f : main) {
            if (!f.pkg.equals("io") || !f.name.matches("[A-Z]\\w*IO")) {
                continue;
            }
            String x = f.name;
            if (!containsFile(main, "io/hardware/" + x + "Hardware.java")) {
                bad.add(f.rel + " has no io/hardware/" + x + "Hardware");
            }
            if (!containsName(sim, x + "Sim")) {
                bad.add(f.rel + " has no sim version (" + x + "Sim under the test sim/ package)");
            }
            if (!mentionedIn(main, "io/replay", x)) {
                bad.add(f.rel + " has no replay support (no io/replay class names " + x + ")");
            }
        }
        assertNoViolations("ioTriplets", bad);
    }

    @Test
    public void pedroImportSeam() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(pedroImportsIn(f, false));
        }
        for (JavaFile f : SourceScan.javaFiles(SourceScan.teamTestDir())) {
            bad.addAll(pedroImportsIn(f, true));
        }
        assertNoViolations("pedroImportSeam", bad);
    }

    @Test
    public void wallClockScan() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(wallClockIn(f));
        }
        assertNoViolations("wallClockScan", bad);
    }

    @Test
    public void diagnosticsReaders() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(diagnosticsReadsIn(f));
        }
        assertNoViolations("diagnosticsReaders", bad);
    }

    @Test
    public void noSharedBenchInTeamMain() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(sharedBenchUsesIn(f));
        }
        assertNoViolations("noSharedBenchInTeamMain", bad);
    }

    // ------------------------------------------------------------------------------------- the scanners fail on bad code

    @Test
    public void sharedBenchScannerCatchesImportsAndFullNames() {
        assertEquals(1, sharedBenchUsesIn(file("opmodes/Bad.java", "import " + SHARED_BENCH + ".TxMix;")).size());
        assertEquals(1, sharedBenchUsesIn(file("opmodes/Bad.java", "import static " + SHARED_BENCH + ".TxMix.QUIET;"))
                .size());
        assertEquals(1, sharedBenchUsesIn(file("check/Bad.java", "Object k = new " + SHARED_BENCH + ".K1Rk4Flight();"))
                .size());
        assertEquals(0, sharedBenchUsesIn(file("check/Ok.java", "import org.firstinspires.ftc.shared.fieldmath.Stats;"))
                .size());
        assertEquals(0, sharedBenchUsesIn(file("check/Ok.java", "// " + SHARED_BENCH + " in a comment")).size());
        assertEquals(1, sharedBenchUsesIn(file("opmodes/Bad.java", "import " + SHARED_ANALYZE + ".Fl02Analyzer;"))
                .size());
        assertEquals(1, sharedBenchUsesIn(file("check/Bad.java", "import " + SHARED_WRITER + ";")).size());
    }

    @Test
    public void m1ScannersCatchPedroWallClockAndDiagnosticsReads() {
        assertEquals(1, pedroImportsIn(file("drive/Bad.java", "import com.pedropathing.follower.Follower;"), false).size());
        assertEquals(1, pedroImportsIn(file("io/hardware/Bad.java", "import com.pedropathing.geometry.Pose;"), false).size());
        assertEquals(0, pedroImportsIn(file("drive/PedroBridge.java", "import com.pedropathing.follower.Follower;"), false)
                .size());
        assertEquals(0, pedroImportsIn(file("io/hardware/PedroLocalizerShim.java", "import com.pedropathing.ftc.X;"), false)
                .size());
        assertEquals(0, pedroImportsIn(file("sim/world/Ok.java", "import com.pedropathing.geometry.Pose;"), true).size());
        assertEquals(1, pedroImportsIn(file("auto/Bad.java", "import com.pedropathing.geometry.Pose;"), true).size());
        assertEquals("the arch test names Pedro only in strings", 0,
                pedroImportsIn(file("arch/Ok.java", "String s = \"import com.pedropathing.X;\";"), true).size());

        assertEquals(1, wallClockIn(file("subsystems/Bad.java", "long t = System.nanoTime();")).size());
        assertEquals(2, wallClockIn(file("opmodes/Bad.java", "ElapsedTime t = new ElapsedTime();")).size());
        assertEquals(1, wallClockIn(file("telemetry/Bad.java", "long t = SystemClock.uptimeMillis();")).size());
        assertEquals(0, wallClockIn(file("core/MonotonicClock.java", "long t = System.nanoTime();")).size());
        assertEquals(0, wallClockIn(file("io/hardware/HubIOHardware.java", "long t = System.nanoTime();")).size());
        assertEquals(0, wallClockIn(file("logging/LogWriterThread.java", "long t = System.currentTimeMillis();")).size());
        assertEquals(1, wallClockIn(file("logging/LogWriter.java", "long t = System.currentTimeMillis();")).size());

        assertEquals(1, diagnosticsReadsIn(file("superstructure/Bad.java", "LoopTimer t;")).size());
        assertEquals(1, diagnosticsReadsIn(file("auto/exec/Bad.java", "int n = tx.txTotal();")).size());
        assertEquals(1, diagnosticsReadsIn(file("io/hardware/Bad.java", "int n = tx.txOf(TxKind.BULK);")).size());
        assertEquals(0, diagnosticsReadsIn(file("io/hardware/Ok.java", "tx.add(TxKind.BULK);")).size());
        assertEquals(0, diagnosticsReadsIn(file("telemetry/Ok.java", "int n = tx.txTotal(); LoopTimer t;")).size());
        assertEquals(0, diagnosticsReadsIn(file("Robot.java", "LoopTimer t; int n = tx.txTotal();")).size());
    }


    @Test
    public void bannedCallsScannerCatchesEachBannedCall() {
        String[] bad = {
                "long t = System.nanoTime();", "long t = System.currentTimeMillis();", "ElapsedTime t;",
                "double r = Math.random();", "Random r = new Random();", "Thread.sleep(5);",
                "Map<A, B> m = new HashMap<>();", "Set<A> s = new HashSet<>();", "double y = Math.sin(x);",
                "double y = Math.atan2(a, b);", "double y = Math.pow(a, 2);", "double y = Math.hypot(a, b);",
                "Map<A, B> m = new java.util.HashMap<>();", "double y = java.lang.Math.sin(x);",
                "Map<A, B> m = new ConcurrentHashMap<>();", "Map<A, B> m = new IdentityHashMap<>();",
                "Map<A, B> m = new Hashtable<>();", "Map<A, B> m = new java.util.concurrent.ConcurrentHashMap<>();",
                "double y = Math.sinh(x);", "double y = Math.log10(x);", "double y = Math.log1p(x);",
                "double y = Math.expm1(x);", "double y = Math.tanh(x);", "int r = ThreadLocalRandom.current().nextInt();",
                "SplittableRandom r;", "Instant t = Instant.now();", "long t = SystemClock.uptimeMillis();",
                "Random r = new java.util.Random();",
        };
        for (String line : bad) {
            assertEquals(line, 1, bannedCallsIn(file("math/Bad.java", line)).size());
        }
        String[] ok = {
                "double y = StrictMath.sin(x);", "double y = Math.sqrt(x);", "double y = Math.abs(x);",
                "Random r = new Random(42);", "Map<A, B> m = new LinkedHashMap<>();", "// Math.sin(x) in a comment",
                "String s = \"System.nanoTime()\";", "double y = Math.toRadians(x);",
                "double y = java.lang.StrictMath.sin(x);", "Map<A, B> m = new java.util.LinkedHashMap<>();",
                "double y = Math.floor(x);",
        };
        for (String line : ok) {
            assertEquals(line, 0, bannedCallsIn(file("math/Ok.java", line)).size());
        }
    }

    @Test
    public void importScannersCatchImpureTeamImportsKineticInputsAndEverySdkFullName() {
        String root = SourceScan.ROOT_PACKAGE;
        assertEquals(1, impureTeamImportsIn(file("shot/Bad.java", "import " + root + ".io.hardware.Devices;")).size());
        assertEquals(1, impureTeamImportsIn(file("shot/Bad.java", "import static " + root + ".kinetic.KineticSetup.once;"))
                .size());
        assertEquals(1, impureTeamImportsIn(file("game/Bad.java", "import " + root + ".telemetry.Topics;")).size());
        assertEquals(1, impureTeamImportsIn(file("game/Bad.java", "import " + root + ".auto.exec.RouteRunner;")).size());
        assertEquals(0, impureTeamImportsIn(file("shot/Ok.java", "import " + root + ".subsystems.TurretWrap;")).size());
        assertEquals(0, impureTeamImportsIn(file("superstructure/Ok.java", "import " + root + ".RobotState;")).size());
        assertEquals("only RobotState from the root package", 1,
                impureTeamImportsIn(file("superstructure/Bad.java", "import " + root + ".Robot;")).size());
        assertEquals(0, impureTeamImportsIn(file("shot/Ok.java", "import " + root + ".config.QbTuning.Shooter;\n"
                + "import " + root + ".config.generated.QbConfig;\nimport " + root + ".math.Pose2;")).size());
        assertEquals(1, kineticInputsIn(file("check/Bad.java", "import static com.kinetic.Kinetic.number;")).size());
        assertEquals(1, kineticInputsIn(file("check/Bad.java", "double x = Kinetic.toggle(\"a\", false);")).size());
        assertEquals(0, kineticInputsIn(file("check/Ok.java", "import com.kinetic.KineticTunable;")).size());
        assertEquals(2, sdkHardwareFullNamesIn(file("shot/Bad.java",
                "Object a = (com.qualcomm.robotcore.hardware.DcMotor) x;\n"
                        + "Object b = (com.qualcomm.robotcore.hardware.Servo) y;")).size());
        assertEquals(0, sdkHardwareFullNamesIn(file("io/hardware/Ok.java",
                "import com.qualcomm.robotcore.hardware.DcMotor;")).size());
    }

    @Test
    public void unitNameScannerCatchesInchesAndDegrees() {
        assertEquals(1, nonSiNamesIn(file("shot/Bad.java", "double rangeIn = 3;")).size());
        assertEquals(1, nonSiNamesIn(file("shot/Bad.java", "double turretDeg = 3;")).size());
        assertEquals(1, nonSiNamesIn(file("shot/Bad.java", "static final double MAX_RANGE_IN = 3;")).size());
        assertEquals("a reviewed state name", 0, nonSiNamesIn(file("superstructure/Ok.java",
                "enum Shovel { STOW, SWEEP_IN }")).size());
        assertEquals(1, nonSiNamesIn(file("superstructure/Bad.java", "enum Shovel { STOW, REACH_IN }")).size());
        assertEquals(0, nonSiNamesIn(file("shot/Ok.java", "double rangeM = 3; double turretRad = 1; int index = 0;")).size());
        assertEquals("a listed file is exempt", 0, nonSiNamesIn(file("auto/exec/AutoActions.java",
                "class Old { double rangeIn; }")).size());
    }

    @Test
    public void stripperKeepsLengthAndLines() {
        String s = "a /* x\ny */ b // c\n\"d\\\"e\" 'f' g";
        String code = SourceScan.stripCommentsAndStrings(s);
        assertEquals(s.length(), code.length());
        assertEquals(s.indexOf('\n'), code.indexOf('\n'));
        assertTrue(code.contains("b"));
        assertTrue(code.endsWith("g"));
        assertFalse(code.contains("x") || code.contains("c") || code.contains("d") || code.contains("f"));
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    /** Imports and full-name uses of {@link #SHARED_BENCH} in one team main file. */
    static List<String> sharedBenchUsesIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        String code = f.code.replaceAll("(?m)^\\s*(import|package)\\s[^;]*;", "");
        for (String banned : SHARED_TEST_ONLY) {
            for (String imp : f.imports()) {
                if (imp.equals(banned) || imp.startsWith(banned + ".")) {
                    out.add(f.rel + " imports " + imp + " (the bench kernels, the analyzer, and the writer are for"
                            + " FieldLab, the laptop, and tests only)");
                }
            }
            Matcher m = Pattern.compile("\\b" + Pattern.quote(banned) + "\\b").matcher(code);
            while (m.find()) {
                out.add(f.at(m.start()) + " names " + banned + " by its full name");
            }
        }
        return out;
    }

    /** Pedro imports outside the seam: main code only in {@link #PEDRO_MAIN_FILES}; test code only in sim and drive. */
    static List<String> pedroImportsIn(JavaFile f, boolean test) {
        List<String> out = new ArrayList<>();
        boolean allowed = test ? inTestPackages(f, PEDRO_TEST_PACKAGES) : PEDRO_MAIN_FILES.contains(f.rel);
        if (allowed) {
            return out;
        }
        for (String imp : f.imports()) {
            if (imp.startsWith("com.pedropathing.")) {
                out.add(f.rel + (test ? " (test)" : "") + " imports " + imp + " (Pedro only in "
                        + (test ? "the test sim and drive packages" : PEDRO_MAIN_FILES) + ")");
            }
        }
        Matcher m = Pattern.compile("\\bcom\\s*\\.\\s*pedropathing\\s*\\.").matcher(
                f.code.replaceAll("(?m)^\\s*(import|package)\\s[^;]*;", ""));
        while (m.find()) {
            out.add(f.rel + " names com.pedropathing by its full name outside the seam");
        }
        return out;
    }

    static List<String> wallClockIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        if (startsWithAny(f.rel, WALL_CLOCK_ALLOWED)) {
            return out;
        }
        Matcher m = WALL_CLOCK.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " reads the wall clock '" + m.group().trim() + "' (ARCHITECTURE.md 15: the loop"
                    + " clock comes from core/Clock; only core/MonotonicClock, io/hardware, and logging/LogWriterThread)");
        }
        return out;
    }

    static List<String> diagnosticsReadsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        if (startsWithAny(f.rel, DIAGNOSTICS_READERS)) {
            return out;
        }
        Matcher m = LOOP_TIMER_USE.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " uses LoopTimer (G24: only Robot, telemetry, and logging; decisions read TimingInputs)");
        }
        m = TX_READER_USE.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " reads TxCounter '" + m.group(1) + "' (G24: only Robot, telemetry, and logging)");
        }
        return out;
    }

    private static boolean inTestPackages(JavaFile f, List<String> pkgs) {
        for (String p : pkgs) {
            if (f.pkg.equals(p) || f.pkg.startsWith(p + "/")) {
                return true;
            }
        }
        return false;
    }

    static List<String> bannedCallsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        Matcher m = BANNED.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " calls banned '" + m.group().trim() + "' in a pure package"
                    + " (use StrictMath, the loop clock, or a seeded random)");
        }
        return out;
    }

    /**
     * A pure package imports only pure or pure* team packages, so purity holds transitively: never
     * {@code io/hardware}, {@code opmodes}, {@code kinetic}, {@code telemetry}, {@code auto/exec}, or any other impure package.
     * The pure* packages are allowed because {@link #pureStarSeams} keeps them free of every platform import but their one
     * named seam.
     */
    static List<String> impureTeamImportsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        for (String imp : f.imports()) {
            if (!imp.startsWith(SourceScan.ROOT_PACKAGE + ".")) {
                continue;
            }
            String pkg = teamPackageOf(imp.substring(SourceScan.ROOT_PACKAGE.length() + 1));
            if (!PURE.contains(pkg) && !PURE_STAR.contains(pkg) && !PURE_ROOT_IMPORTS.contains(imp)) {
                out.add(f.rel + " (pure) imports " + imp + " from the impure team package '" + pkg + "'");
            }
        }
        return out;
    }

    /** The package path of a team name under the root package: the segments before the first capitalized one. */
    static String teamPackageOf(String name) {
        StringBuilder b = new StringBuilder();
        for (String seg : name.split("\\.")) {
            if (seg.isEmpty() || Character.isUpperCase(seg.charAt(0)) || seg.equals("*")) {
                break;
            }
            if (b.length() > 0) {
                b.append('/');
            }
            b.append(seg);
        }
        return b.toString();
    }

    static List<String> kineticInputsIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        Matcher m = KINETIC_INPUT.matcher(f.code);
        while (m.find()) {
            out.add(f.at(m.start()) + " reads a Kinetic dashboard input (only opmodes/tuning and opmodes/beta may)");
        }
        return out;
    }

    /** Every full-name use of an SDK hardware class outside an import line. */
    static List<String> sdkHardwareFullNamesIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        String needle = "com.qualcomm.robotcore.hardware.";
        for (int i = f.code.indexOf(needle); i >= 0; i = f.code.indexOf(needle, i + needle.length())) {
            int lineStart = f.code.lastIndexOf('\n', i) + 1;
            if (!f.code.substring(lineStart, i).trim().startsWith("import")) {
                out.add(f.at(i) + " names SDK hardware by its full name");
            }
        }
        return out;
    }

    static List<String> nonSiNamesIn(JavaFile f) {
        List<String> out = new ArrayList<>();
        if (NON_SI_FILES.contains(f.rel)) {
            return out; // listed above
        }
        Matcher m = NON_SI_NAME.matcher(f.code);
        while (m.find()) {
            if (SI_NAME_EXCEPTIONS.contains(m.group())) {
                continue;
            }
            out.add(f.at(m.start()) + " uses the non-SI name '" + m.group() + "' (PORT-MAP.md P2: SI inside, unit in the name)");
        }
        return out;
    }

    private static List<String> fullyQualifiedPlatformUses(JavaFile f) {
        List<String> out = new ArrayList<>();
        String body = f.code.replaceAll("(?m)^\\s*(import|package)\\s[^;]*;", "");
        for (String p : PLATFORM_PREFIXES) {
            int i = body.indexOf(p);
            if (i >= 0 && (i == 0 || !Character.isJavaIdentifierPart(body.charAt(i - 1)) && body.charAt(i - 1) != '.')) {
                out.add(f.rel + " names " + p + "* by its full name in a pure package");
            }
        }
        return out;
    }

    private static String declaredPackage(JavaFile f) {
        Matcher m = Pattern.compile("(?m)^\\s*package\\s+([\\w.]+)\\s*;").matcher(f.code);
        return m.find() ? m.group(1) : "(none)";
    }

    private static boolean startsWithAny(String s, List<String> prefixes) {
        for (String p : prefixes) {
            if (s.startsWith(p)) {
                return true;
            }
        }
        return false;
    }

    private static boolean containsFile(List<JavaFile> files, String rel) {
        for (JavaFile f : files) {
            if (f.rel.equals(rel)) {
                return true;
            }
        }
        return false;
    }

    private static boolean containsName(List<JavaFile> files, String name) {
        for (JavaFile f : files) {
            if (f.name.equals(name)) {
                return true;
            }
        }
        return false;
    }

    private static boolean mentionedIn(List<JavaFile> files, String pkg, String word) {
        Pattern p = Pattern.compile("\\b" + Pattern.quote(word) + "\\b");
        for (JavaFile f : files) {
            if (f.pkg.equals(pkg) && p.matcher(f.code).find()) {
                return true;
            }
        }
        return false;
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
