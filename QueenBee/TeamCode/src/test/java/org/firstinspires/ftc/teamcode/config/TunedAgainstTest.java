package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.TreeSet;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * C16 (CONFIG-GEN.md 10.4): every {@code @TunedAgainst} stamp on a {@link QbTuning} field equals the current
 * {@code QbConfig.Meta.STAMP_<group>}. When the CAD changes a value in a stamp group, emit writes a new hash and this test
 * names the fields to re-tune.
 */
public class TunedAgainstTest {
    /** The stamp groups (tools/qbdata/stamps.json; VISOR_POSITIONS went with the retired visor). */
    private static final String[] GROUPS = {
            "HOOD_MAP", "SHOVEL_POSITIONS", "GATE_PHASE", "RELEASE_OFFSETS", "TURRET_ZERO"};

    /**
     * Groups with no QbTuning field yet: the hood servo map comes with Hood (M4); the shovel positions come with ShovelIO
     * and SHOVEL-SPEC-v2 (M5). Each must gain a stamped field when its tunables land.
     */
    private static final Set<String> NO_FIELD_YET = new TreeSet<>(Arrays.asList("HOOD_MAP", "SHOVEL_POSITIONS"));

    @Test
    public void everyStampMatchesTheCurrentGeometry() throws ReflectiveOperationException {
        List<String> bad = new ArrayList<>();
        for (Field f : stampedFields()) {
            TunedAgainst a = f.getAnnotation(TunedAgainst.class);
            String name = f.getDeclaringClass().getSimpleName() + "." + f.getName();
            String now = stamp(a.stamp());
            if (now == null) {
                bad.add(name + " names stamp group " + a.stamp() + ", which QbConfig.Meta does not have");
            } else if (!now.equals(a.value())) {
                bad.add(group(a.stamp()) + " geometry changed in the CAD since " + name + " was tuned: re-tune it, then set"
                        + " @TunedAgainst value to " + now + " (was " + a.value() + ")");
            }
        }
        if (!bad.isEmpty()) {
            fail(String.join("\n", bad));
        }
    }

    @Test
    public void stampsSitOnlyOnTunables() {
        for (Field f : stampedFields()) {
            int m = f.getModifiers();
            assertTrue(f.getName() + ": @TunedAgainst belongs on a public static, non-final QbTuning field",
                    Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m));
        }
    }

    @Test
    public void everyGroupIsStampedOrWaiting() throws ReflectiveOperationException {
        Set<String> used = new TreeSet<>();
        for (Field f : stampedFields()) {
            used.add(f.getAnnotation(TunedAgainst.class).stamp());
        }
        for (String g : GROUPS) {
            assertTrue("QbConfig.Meta has no STAMP_" + g, stamp(g) != null);
            if (NO_FIELD_YET.contains(g)) {
                assertTrue(g + " now has a stamped field: remove it from NO_FIELD_YET", !used.contains(g));
            } else {
                assertTrue("no QbTuning field is stamped against " + g, used.contains(g));
            }
        }
    }

    private static List<Field> stampedFields() {
        List<Field> out = new ArrayList<>();
        for (Class<?> c : QbTuning.class.getDeclaredClasses()) {
            for (Field f : c.getDeclaredFields()) {
                if (f.getAnnotation(TunedAgainst.class) != null) {
                    out.add(f);
                }
            }
        }
        return out;
    }

    /** QbConfig.Meta.STAMP_<group>, or null when the group does not exist. */
    private static String stamp(String group) throws IllegalAccessException {
        try {
            return (String) QbConfig.Meta.class.getField("STAMP_" + group).get(null);
        } catch (NoSuchFieldException e) {
            return null;
        }
    }

    private static String group(String stamp) {
        String s = stamp.toLowerCase(Locale.ROOT).replace('_', ' ');
        return Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }
}
