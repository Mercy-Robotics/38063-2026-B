package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticControls;

import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/**
 * The {@code Kinetic.controls} labels equal the table (PORT-MAP.md 6.8, ported {@code ControlLabelsTest}): one label per
 * gamepad of every row in the OpMode, phase, and mode; Kinetic control ids as {@code KineticControls.normalize} keeps
 * them; at most 64 per map; no control labeled twice on one gamepad in one phase.
 */
public class BindingsKineticLabelsTest {
    @Test
    public void labelsEqualTheTableRows() {
        for (Bindings.OpMode o : Bindings.OpMode.values()) {
            for (TeleOpMode m : TeleOpMode.values()) {
                List<String> want = new ArrayList<>();
                for (Bindings.Row r : Bindings.rows()) {
                    if (r.opMode != o || !r.in(m)) {
                        continue;
                    }
                    for (int pad = 0; pad < 2; pad++) {
                        if (r.pad.covers(pad)) {
                            want.add((pad + 1) + " " + r.control.kineticId + " " + r.label + " " + r.phase);
                        }
                    }
                }
                List<String> got = new ArrayList<>();
                for (Bindings.Label l : Bindings.labels(o, m)) {
                    got.add(l.gamepad + " " + l.control + " " + l.action + " "
                            + (l.initOnly ? Bindings.Phase.INIT : Bindings.Phase.PLAY));
                }
                assertEquals(o + " " + m, new TreeSet<>(want), new TreeSet<>(got));
                assertEquals(o + " " + m + ": no duplicate label", want.size(), got.size());
                assertTrue(o + " " + m + ": at most 64 bindings per Kinetic map", got.size() <= 64);
            }
        }
    }

    @Test
    public void controlIdsAreKineticIdsAndModesAreKineticWords() {
        Set<String> words = new TreeSet<>();
        words.add(KineticControls.PRESS);
        words.add(KineticControls.HOLD);
        words.add(KineticControls.AXIS);
        for (Bindings.Control c : Bindings.Control.values()) {
            assertEquals(c.name(), c.kineticId, KineticControls.normalize(c.kineticId));
        }
        for (Bindings.Label l : Bindings.labels(Bindings.OpMode.QB_TELEOP, TeleOpMode.AUTO_SCORE)) {
            assertTrue(l.kind, words.contains(l.kind));
            assertTrue(l.action, !l.action.isEmpty() && l.action.length() <= Bindings.LABEL_MAX);
        }
    }

    @Test
    public void oneLabelPerControlPerGamepadPerPhase() {
        for (Bindings.OpMode o : Bindings.OpMode.values()) {
            for (TeleOpMode m : TeleOpMode.values()) {
                Set<String> seen = new TreeSet<>();
                for (Bindings.Label l : Bindings.labels(o, m)) {
                    assertTrue(o + " " + m + " " + l, seen.add(l.gamepad + l.control + l.initOnly));
                }
            }
        }
    }
}
