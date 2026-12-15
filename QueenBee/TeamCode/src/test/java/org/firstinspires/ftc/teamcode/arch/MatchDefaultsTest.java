package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * Championship T2, the source-scan half (TEST-PLAN.md 4.1 and 4.23; M0-PLAN.md 3.5). FTC keeps static fields alive from one
 * OpMode to the next, so a mutable static is state that can leak from practice or a tuning run into a match. Every non-final
 * static field of the team main code must be either in {@code config/QbTuning} (the one tunables home, reset from the
 * committed values plus Kinetic's saved tuning) or named, with a reason, in the reviewed allowlist
 * {@code src/test/resources/arch/mutable-statics.txt}. A non-private {@code static final} array, collection, or map counts
 * as mutable too (any class can write its elements; review m1, 2026-12-14). The runtime half (each match-read static equals its match default at
 * every match OpMode {@code init()}) comes with the real OpModes in M5.
 * <p>
 * Fields are found by reflection over every top-level class of the team main code and its nested classes (loaded without
 * running static initializers). An allowlist line is {@code <class name after org.firstinspires.ftc.teamcode.>#<field>},
 * then {@code  -- <reason>}; nested classes use {@code $}.
 */
public class MatchDefaultsTest {
    static final String TUNING_CLASS = SourceScan.ROOT_PACKAGE + ".config.QbTuning";
    static final String ALLOWLIST = "TeamCode/src/test/resources/arch/mutable-statics.txt";

    @Test
    public void everyMutableStaticIsTunableOrReviewed() throws Exception {
        Map<String, String> allow = allowlist();
        List<String> found = mutableStatics();
        List<String> bad = new ArrayList<>();
        for (String key : found) {
            if (!allow.containsKey(key)) {
                bad.add(key + " is a mutable static outside QbTuning: make it final, move it into QbTuning, or add it to "
                        + ALLOWLIST + " with a reason");
            }
        }
        for (String key : allow.keySet()) {
            if (!found.contains(key)) {
                bad.add(ALLOWLIST + " lists " + key + ", which is no longer a mutable static: remove the line");
            }
        }
        if (!bad.isEmpty()) {
            fail(String.join("\n", bad));
        }
    }

    @Test
    public void everyAllowlistLineHasAReason() {
        for (Map.Entry<String, String> e : allowlist().entrySet()) {
            assertFalse(e.getKey() + " needs a reason after ' -- '", e.getValue().trim().isEmpty());
        }
    }

    @Test
    public void tuningFieldsAreFoundAndExempt() throws Exception {
        assertTrue("the scan must see QbTuning's tunables (exempt) to prove it reads nested classes",
                countTuningStatics() > 50);
    }

    /**
     * M3-PLAN.md section 10 and G15: the localization values a match build must carry (MATCH_LOCK, ARCHITECTURE.md 18; the
     * constant itself comes with the match OpModes). Read from the committed source, so a test that changes a tunable at
     * run time cannot hide a bad commit: the estimator in SHADOW until the LOCALIZATION.md 12.3 gate, the wall gate escape
     * off (README L1), the gyro guard on (DISABLE_GYRO_GUARD false; auto-spin sim R4 sets it in the test tree only), the
     * AUTO heading trip action HOLD (R-SPIN-1), and the FLOWER dock anchor off until SHOVEL-SPEC-v2 is approved.
     */
    @Test
    public void committedLocalizationDefaultsAreMatchSafe() {
        File file = new File(SourceScan.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/QbTuning.java");
        String src = SourceScan.read(file.toPath());
        String loc = src.substring(src.indexOf("public static final class Loc {"));
        String[][] want = {
                {"int", "EST_MODE", "0"},
                {"boolean", "WALL_ESCAPE_ENABLED", "false"},
                {"boolean", "DISABLE_GYRO_GUARD", "false"},
                {"int", "AUTO_HEADING_DISAGREE_ACTION", "0"},
                {"boolean", "FLOWER_DOCK_ENABLED", "false"},
        };
        for (String[] w : want) {
            String decl = "public static " + w[0] + " " + w[1] + " = " + w[2] + ";";
            assertTrue("QbTuning.Loc must commit " + decl, loc.contains(decl));
        }
        // The codes those literals mean.
        assertTrue(org.firstinspires.ftc.teamcode.config.QbTuning.Loc.EST_SHADOW == 0);
        assertTrue(com.kinetic.KineticPoseEstimator.SHADOW == 0);
        assertTrue(org.firstinspires.ftc.teamcode.config.QbTuning.Loc.ACTION_HOLD == 0);
    }

    /**
     * M4-PLAN.md 1.1 and 3.3: the shot's committed switches are the match-safe defaults (README A12: no fix, no shot, the
     * hand shot included; the lob ON, locked by its own measurements, G8), and the committed trims sit inside their
     * bounds. Under MATCH_LOCK the trims are frozen and no surface rebuild runs (SURFACE and SOLVE test those paths).
     */
    @Test
    public void committedShotDefaultsAreMatchSafe() {
        File file = new File(SourceScan.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/QbTuning.java");
        String src = SourceScan.read(file.toPath());
        String shot = src.substring(src.indexOf("public static final class Shot {"));
        String[][] want = {
                {"boolean", "HAND_SHOT_IGNORES_FIX", "false"},
                {"boolean", "FLOWER_LOB_ENABLED", "true"},
        };
        for (String[] w : want) {
            String decl = "public static " + w[0] + " " + w[1] + " = " + w[2] + ";";
            assertTrue("QbTuning.Shot must commit " + decl, shot.contains(decl));
        }
        double vMax = org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_V_MAX_REL;
        double psiMax = org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_PSI_MAX_DEG;
        double[][] v = {org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_V_POLLEN_DOWN,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_V_POLLEN_RAISED,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_V_NECTAR_DOWN,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_V_NECTAR_RAISED};
        double[][] psi = {org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_PSI_POLLEN_DOWN_DEG,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_PSI_POLLEN_RAISED_DEG,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_PSI_NECTAR_DOWN_DEG,
                org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_PSI_NECTAR_RAISED_DEG};
        for (int t = 0; t < 4; t++) {
            assertTrue(v[t].length == org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_BINS);
            assertTrue(psi[t].length == org.firstinspires.ftc.teamcode.config.QbTuning.Shot.TRIM_BINS);
            for (int i = 0; i < v[t].length; i++) {
                assertTrue("speed trim inside its bound", Math.abs(v[t][i]) <= vMax);
                assertTrue("azimuth trim inside its bound", Math.abs(psi[t][i]) <= psiMax);
            }
        }
    }

    /**
     * M5-PLAN.md 1.1 and 3.2: every {@code DISABLE_} pit switch is committed false (any {@code QbTuning} class; the INIT
     * report lists one that is on in red), the FLOWER pull waits for its recorded bench test ({@code Shovel.PULL_BENCH_PASSED}
     * false, G35), and the lift never rises on its own ({@code Lift.AUTO_RAISE} false, G11). Read from the committed
     * source and by reflection, so neither a renamed flag nor a run-time change can hide a bad commit.
     */
    @Test
    public void committedM5DefaultsAreMatchSafe() throws Exception {
        File file = new File(SourceScan.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/QbTuning.java");
        String src = SourceScan.read(file.toPath());
        String shovel = src.substring(src.indexOf("public static final class Shovel {"));
        assertTrue("QbTuning.Shovel must commit PULL_BENCH_PASSED = false",
                shovel.contains("public static boolean PULL_BENCH_PASSED = false;"));
        String lift = src.substring(src.indexOf("public static final class Lift {"));
        assertTrue("QbTuning.Lift must commit AUTO_RAISE = false", lift.contains("public static boolean AUTO_RAISE = false;"));

        java.util.regex.Matcher m = java.util.regex.Pattern.compile(
                "public static (?:final )?boolean (DISABLE_\\w+) = (\\w+);").matcher(src);
        int disables = 0;
        while (m.find()) {
            disables++;
            assertTrue(m.group(1) + " must be committed false", m.group(2).equals("false"));
        }
        // The pit switches of M5-PLAN.md 3.2 plus the M3 gyro guard switch.
        String[] pit = {"DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_FORCED_PARK", "DISABLE_INTAKE",
                "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"};
        Class<?> pitClass = Class.forName(TUNING_CLASS + "$Pit");
        for (String name : pit) {
            assertFalse(name, pitClass.getField(name).getBoolean(null));
        }
        assertTrue("the scan sees every pit switch: " + disables, disables >= pit.length + 1);
        int found = 0;
        for (Class<?> c : allClasses()) {
            if (!c.getName().startsWith(TUNING_CLASS)) {
                continue;
            }
            for (Field f : c.getDeclaredFields()) {
                if (Modifier.isStatic(f.getModifiers()) && f.getName().startsWith("DISABLE_")
                        && f.getType() == boolean.class) {
                    found++;
                    assertFalse(c.getSimpleName() + "." + f.getName() + " is on", f.getBoolean(null));
                }
            }
        }
        assertTrue(found == disables);
        assertFalse(org.firstinspires.ftc.teamcode.config.QbTuning.Shovel.PULL_BENCH_PASSED);
        assertFalse(org.firstinspires.ftc.teamcode.config.QbTuning.Lift.AUTO_RAISE);
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    /**
     * "pkg.Class$Nested#FIELD" (after the root package) for every non-final, non-synthetic static outside QbTuning, and for
     * every non-private static final array, collection, or map (its elements can be written from anywhere).
     */
    static List<String> mutableStatics() throws ClassNotFoundException {
        List<String> out = new ArrayList<>();
        for (Class<?> c : allClasses()) {
            if (c.getName().equals(TUNING_CLASS) || c.getName().startsWith(TUNING_CLASS + "$")) {
                continue;
            }
            for (Field f : c.getDeclaredFields()) {
                int mod = f.getModifiers();
                if (Modifier.isStatic(mod) && !f.isSynthetic() && (!Modifier.isFinal(mod) || exposedContainer(f))) {
                    out.add(c.getName().substring(SourceScan.ROOT_PACKAGE.length() + 1) + "#" + f.getName());
                }
            }
        }
        return out;
    }

    /** A non-private field whose contents stay writable after a final assignment. */
    static boolean exposedContainer(Field f) {
        Class<?> t = f.getType();
        return !Modifier.isPrivate(f.getModifiers())
                && (t.isArray() || Collection.class.isAssignableFrom(t) || Map.class.isAssignableFrom(t));
    }

    private static int countTuningStatics() throws ClassNotFoundException {
        int n = 0;
        for (Class<?> c : allClasses()) {
            if (c.getName().equals(TUNING_CLASS) || c.getName().startsWith(TUNING_CLASS + "$")) {
                for (Field f : c.getDeclaredFields()) {
                    if (Modifier.isStatic(f.getModifiers()) && !Modifier.isFinal(f.getModifiers())) {
                        n++;
                    }
                }
            }
        }
        return n;
    }

    private static List<Class<?>> allClasses() throws ClassNotFoundException {
        List<Class<?>> out = new ArrayList<>();
        ClassLoader loader = MatchDefaultsTest.class.getClassLoader();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            addWithNested(Class.forName(f.className(), false, loader), out);
        }
        return out;
    }

    private static void addWithNested(Class<?> c, List<Class<?>> out) {
        out.add(c);
        for (Class<?> n : c.getDeclaredClasses()) {
            addWithNested(n, out);
        }
    }

    static Map<String, String> allowlist() {
        File file = new File(SourceScan.projectRoot(), ALLOWLIST);
        assertTrue(ALLOWLIST + " is missing", file.isFile());
        Map<String, String> out = new LinkedHashMap<>();
        for (String raw : SourceScan.read(file.toPath()).split("\n")) {
            String line = raw.trim();
            if (line.isEmpty() || line.startsWith("#")) {
                continue;
            }
            int sep = line.indexOf(" -- ");
            String key = (sep < 0 ? line : line.substring(0, sep)).trim();
            String reason = sep < 0 ? "" : line.substring(sep + 4).trim();
            out.put(key, reason);
        }
        return out;
    }
}
