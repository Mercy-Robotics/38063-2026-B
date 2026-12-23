package org.firstinspires.ftc.teamcode.arch;

import com.kinetic.KineticPoseEstimator;
import org.firstinspires.ftc.teamcode.localization.ContactAnchors;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.WallUpdate;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.superstructure.LiftMachine;

import static org.junit.Assert.assertEquals;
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
 * Championship T2, the source-scan half. FTC keeps static fields alive from one
 * OpMode to the next, so a mutable static is state that can leak from practice or a tuning run into a match. Every non-final
 * static field of the team main code must be either in {@code config/QbTuning} (the one tunables home, reset from the
 * committed values plus Kinetic's saved tuning) or named, with a reason, in the reviewed allowlist
 * {@code src/test/resources/arch/mutable-statics.txt}. A non-private {@code static final} array, collection, or map counts
 * as mutable too (any class can write its elements). The runtime half (each match-read static equals its match default at
 * every match OpMode {@code init()}) comes with the real OpModes in.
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
     * The localization values a match build must carry (the
     * constant itself comes with the match OpModes). Read from the committed source, so a test that changes a tunable at
     * run time cannot hide a bad commit: the estimator in SHADOW until the gate, the wall gate escape
     * off, the gyro guard on (DISABLE_GYRO_GUARD false; auto-spin sim R4 sets it in the test tree only), the
     * AUTO heading trip action HOLD (R-SPIN-1), and the FLOWER dock anchor off until SHOVEL-SPEC-v2 is approved.
     */
    @Test
    public void localizationDefaultsAreMatchSafe() {
        assertFalse(new WallUpdate.Params().escapeEnabled);
        assertFalse(new ContactAnchors.Params().flowerDockEnabled);
        assertFalse(new GyroGuard().disabled);
        assertEquals(KineticPoseEstimator.SHADOW, new QbLocalizer(null).estimatorMode());
    }

    /**
     * The shot's committed switches are the match-safe defaults (no fix, no shot, the
     * hand shot included; the lob ON, locked by its own measurements), and the committed trims sit inside their
     * bounds. Under MATCH_LOCK the trims are frozen and no surface rebuild runs (SURFACE and SOLVE test those paths).
     */
    @Test
    public void shotDefaultsAreMatchSafe() {
        ShotParams p = new ShotParams();
        assertFalse(p.handShotIgnoresFix);
        assertTrue(p.flowerLobEnabled);
        for (int piece = 0; piece < 2; piece++) {
            for (boolean raised : new boolean[]{false, true}) {
                for (int i = 0; i < ShotParams.TRIM_BINS; i++) {
                    assertTrue(Math.abs(p.trimV(piece, raised)[i]) <= p.trimVMaxRel);
                    assertTrue(Math.abs(p.trimPsiRad(piece, raised)[i]) <= p.trimPsiMaxRad);
                }
            }
        }
    }

    /**
     * Every {@code DISABLE_} pit switch is committed false (any {@code QbTuning} class; the INIT
     * report lists one that is on in red), the FLOWER pull waits for its recorded bench test ({@code Shovel.PULL_BENCH_PASSED}
     * false), and the lift never rises on its own ({@code Lift.AUTO_RAISE} false). Read from the committed
     * source and by reflection, so neither a renamed flag nor a run-time change can hide a bad commit.
     */
    @Test
    public void mechanismDefaultsAreMatchSafe() throws Exception {
        String src = SourceScan.read(new File(SourceScan.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/QbTuning.java").toPath());
        assertTrue(src.contains("public static boolean PULL_BENCH_PASSED = false;"));
        assertFalse(new LiftMachine().autoRaise);
        String[] pit = {"DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_FORCED_PARK", "DISABLE_INTAKE",
                "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"};
        for (String name : pit) {
            assertTrue(name, src.contains("public static boolean " + name + " = false;"));
        }
        assertEquals(pit.length, Class.forName(TUNING_CLASS + "$Pit").getFields().length);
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
