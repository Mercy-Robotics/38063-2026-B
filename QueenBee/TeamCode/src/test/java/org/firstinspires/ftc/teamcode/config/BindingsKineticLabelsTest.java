package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticControls;

import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.junit.Test;

import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/** The labels as Kinetic takes them. The golden sheet in {@link BindingsTest} pins their text. */
public class BindingsKineticLabelsTest {
    @Test
    public void controlIdsAreKineticIdsAndModesAreKineticWords() {
        Set<String> words = new TreeSet<>();
        words.add(KineticControls.PRESS);
        words.add(KineticControls.HOLD);
        words.add(KineticControls.AXIS);
        for (Bindings.Control c : Bindings.Control.values()) {
            assertEquals(c.name(), c.kineticId, KineticControls.normalize(c.kineticId));
        }
        for (Bindings.OpMode o : Bindings.OpMode.values()) {
            for (TeleOpMode m : TeleOpMode.values()) {
                List<Bindings.Label> labels = Bindings.labels(o, m);
                assertTrue(o + " " + m + ": at most 64 bindings per Kinetic map", labels.size() <= 64);
                for (Bindings.Label l : labels) {
                    assertTrue(l.kind, words.contains(l.kind));
                }
            }
        }
    }
}
