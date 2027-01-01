package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.KineticPoseEstimator;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.WallUpdate;
import org.firstinspires.ftc.teamcode.shot.ShotParams;

/**
 * FTC keeps statics alive between OpModes, so a mutable static can leak from practice or tuning into a match. Every one
 * outside {@code QbTuning} needs a reason in {@code arch/mutable-statics.txt} (lines {@code Class$Nested#field -- reason});
 * a non-private {@code static final} array, collection, or map counts too. The committed switches must be match-safe.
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
        SourceScan.assertNoViolations(bad);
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

    @Test
    public void localizationDefaultsAreMatchSafe() {
        assertFalse(new WallUpdate.Params().escapeEnabled);
        assertFalse(new GyroGuard().disabled);
        assertEquals(KineticPoseEstimator.SHADOW, new QbLocalizer(null).estimatorMode());
    }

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

    /** Read from the committed source, so a run-time change cannot hide a bad commit. */
    @Test
    public void mechanismDefaultsAreMatchSafe() throws Exception {
        String src = SourceScan.read(new File(SourceScan.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/QbTuning.java").toPath());
        assertTrue(src.contains("public static boolean PULL_BENCH_PASSED = false;"));
        String[] pit = {"DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_FORCED_PARK", "DISABLE_INTAKE",
                "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD",
                "DISABLE_FLOWER_CHECK"};
        for (String name : pit) {
            assertTrue(name, src.contains("public static boolean " + name + " = false;"));
        }
        assertEquals(pit.length, Class.forName(TUNING_CLASS + "$Pit").getFields().length);
    }

    /** "pkg.Class$Nested#FIELD" after the root package, for each mutable static outside {@code QbTuning}. */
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
