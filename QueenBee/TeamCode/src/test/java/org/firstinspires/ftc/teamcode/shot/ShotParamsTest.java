package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.junit.Test;

/**
 * M4-PLAN.md 3.1 (G14): {@link ShotParams} reads every {@code QbTuning.Shot} tunable, each into the field named after it
 * ({@code CD_POLLEN} to {@code cdPollen}; a {@code _DEG} tunable to a {@code ...Rad} field in radians,
 * {@code _DEG_PER_S} to {@code ...RadPerS}), from tuning-view slots, so loop code never reads a tunable.
 */
public class ShotParamsTest {
    private static final double DEG = Math.PI / 180;

    /** The ShotParams field a tunable lands in, and whether it is converted from degrees. */
    static String fieldName(String tunable) {
        String base = tunable;
        String suffix = "";
        if (tunable.endsWith("_DEG_PER_S")) {
            base = tunable.substring(0, tunable.length() - "_DEG_PER_S".length());
            suffix = "RadPerS";
        } else if (tunable.endsWith("_DEG")) {
            base = tunable.substring(0, tunable.length() - 4);
            suffix = "Rad";
        }
        String[] parts = base.toLowerCase().split("_");
        StringBuilder sb = new StringBuilder(parts[0]);
        for (int i = 1; i < parts.length; i++) {
            sb.append(Character.toUpperCase(parts[i].charAt(0))).append(parts[i].substring(1));
        }
        return sb.append(suffix).toString();
    }

    private static List<Field> shotTunables() {
        List<Field> out = new ArrayList<>();
        for (Field f : QbTuning.Shot.class.getDeclaredFields()) {
            int m = f.getModifiers();
            if (Modifier.isPublic(m) && Modifier.isStatic(m) && !Modifier.isFinal(m)) {
                out.add(f);
            }
        }
        return out;
    }

    @Test
    public void everyShotTunableHasItsField() throws Exception {
        List<Field> tunables = shotTunables();
        ShotParams p = ShotParams.defaults();
        List<String> bad = new ArrayList<>();
        for (Field t : tunables) {
            if (t.getName().equals("PRESET_HOOD_DEG")) {
                continue; // one value for both pieces: perPieceHelpers
            }
            String name = fieldName(t.getName());
            Field f;
            try {
                f = ShotParams.class.getField(name);
            } catch (NoSuchFieldException e) {
                bad.add(t.getName() + " has no ShotParams." + name);
                continue;
            }
            double k = t.getName().endsWith("_DEG") || t.getName().endsWith("_DEG_PER_S") ? DEG : 1.0;
            Object want = t.get(null);
            Object got = f.get(p);
            if (want instanceof double[]) {
                double[] w = (double[]) want;
                double[] g = (double[]) got;
                assertEquals(w.length, g.length);
                for (int i = 0; i < w.length; i++) {
                    assertEquals(name + "[" + i + "]", w[i] * k, g[i], 1e-15);
                }
            } else if (want instanceof Double) {
                assertEquals(name, (Double) want * k, (Double) got, 1e-15);
            } else {
                assertEquals(name, want, got);
            }
        }
        if (!bad.isEmpty()) {
            fail(String.join("\n", bad));
        }
    }

    /** A view whose every slot holds a distinct value, so a field read from the wrong slot shows. */
    private static final class DistinctView implements TuningView {
        final List<String> names = new ArrayList<>();
        final List<Class<?>> types = new ArrayList<>();

        DistinctView() {
            for (Field f : shotTunables()) {
                int n = f.getType() == double[].class ? ShotTrim.BINS : 1;
                for (int e = 0; e < n; e++) {
                    names.add("Shot." + f.getName() + "#" + e);
                    types.add(f.getType());
                }
            }
        }

        @Override
        public int slotOf(String name, int element) {
            return names.indexOf(name + "#" + element);
        }

        @Override
        public double getDouble(int slot) {
            Class<?> t = types.get(slot);
            if (t == int.class) {
                return Double.longBitsToDouble(100 + slot);
            }
            if (t == boolean.class) {
                return Double.longBitsToDouble(slot % 2);
            }
            return 1000.0 + slot;
        }
    }

    @Test
    public void fillReadsEachFieldFromItsOwnSlot() throws Exception {
        DistinctView v = new DistinctView();
        ShotParams p = new ShotParams();
        p.bind(v);
        p.fill(v);
        assertNotNull(p.boundView());
        for (Field t : shotTunables()) {
            if (t.getName().equals("PRESET_HOOD_DEG")) {
                assertEquals((1000.0 + v.slotOf("Shot.PRESET_HOOD_DEG", 0)) * DEG, p.presetPollenHoodRad, 1e-9);
                assertEquals(p.presetPollenHoodRad, p.presetNectarHoodRad, 0.0);
                continue;
            }
            Field f = ShotParams.class.getField(fieldName(t.getName()));
            double k = t.getName().endsWith("_DEG") || t.getName().endsWith("_DEG_PER_S") ? DEG : 1.0;
            int slot = v.slotOf("Shot." + t.getName(), 0);
            if (t.getType() == double[].class) {
                double[] g = (double[]) f.get(p);
                for (int e = 0; e < g.length; e++) {
                    assertEquals(t.getName() + "[" + e + "]", (1000.0 + slot + e) * k, g[e], 1e-9);
                }
            } else if (t.getType() == int.class) {
                assertEquals(t.getName(), 100 + slot, f.getInt(p));
            } else if (t.getType() == boolean.class) {
                assertEquals(t.getName(), slot % 2 != 0, f.getBoolean(p));
            } else {
                assertEquals(t.getName(), (1000.0 + slot) * k, f.getDouble(p), 1e-9);
            }
        }
        ShotParams c = new ShotParams();
        c.copyFrom(p);
        assertEquals(p.eta0Nectar, c.eta0Nectar, 0.0);
        assertEquals(p.cdNectar, c.cdNectar, 0.0);
        assertEquals(p.trimVNectarRaised[7], c.trimVNectarRaised[7], 0.0);
    }

    @Test
    public void aMissingTunableFailsAtBind() {
        TuningView empty = new TuningView() {
            @Override
            public int slotOf(String name, int element) {
                return -1;
            }

            @Override
            public double getDouble(int slot) {
                return 0;
            }
        };
        try {
            new ShotParams().bind(empty);
            fail("bind must refuse a view without the Shot tunables");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage().contains("Shot."));
        }
    }

    @Test
    public void perPieceHelpers() {
        ShotParams p = ShotParams.defaults();
        assertEquals(p.cdPollen, p.cd(ShotParams.POLLEN), 0.0);
        assertEquals(p.cdNectar, p.cd(ShotParams.NECTAR), 0.0);
        assertEquals(p.eta0Nectar, p.eta0(ShotParams.NECTAR), 0.0);
        assertEquals(p.presetNectarHoodRad, p.presetHoodRad(ShotParams.NECTAR), 0.0);
        assertTrue(p.trimV(ShotParams.NECTAR, true) == p.trimVNectarRaised);
        assertTrue(p.trimPsiRad(ShotParams.POLLEN, false) == p.trimPsiPollenDownRad);
        assertEquals(55 * DEG, p.presetPollenHoodRad, 1e-15);
    }
}
