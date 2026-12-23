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

    /** Risky localization sources stay off, and the estimator only watches (SHADOW), until each is proven on the robot. */
    @Test
    public void localizationDefaultsAreMatchSafe() {
        assertFalse(new WallUpdate.Params().escapeEnabled);
        assertFalse(new ContactAnchors.Params().flowerDockEnabled);
        assertFalse(new GyroGuard().disabled);
        assertEquals(KineticPoseEstimator.SHADOW, new QbLocalizer(null).estimatorMode());
    }

    /** No fix means no shot, the lob is on, and the committed trims sit inside their bounds. */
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

    /** Every pit switch is off, the FLOWER pull waits for its bench test, and the lift never rises on its own. */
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
