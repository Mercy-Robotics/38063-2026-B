package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.subsystems.ColorClassifier;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lift;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.junit.Test;

/**
 * Every tunable name a SUPER class reads resolves to a QbTuning field (M5-PLAN.md 1.1 SUPER row), so a typo is a test
 * failure, not a silent start value. PENDING names are read with their start value until CORE adds the QbTuning field
 * (docs/m5/handoffs-m5-super.md); a PENDING name that now resolves fails too, so the list only shrinks.
 */
public class TunableNamesTest {
    private static final Class<?>[] CLASSES = {
            AimMachine.class, DegradedModes.class, Escapement.class, FireMachine.class, GateCrank.class,
            IndexMachine.class, JamWatch.class, LiftMachine.class, PassMeter.class, S2Health.class,
            ShovelMachine.class, Superstructure.class, TurretRehome.class, TurretZero.class, ColorClassifier.class,
            Indexer.class, Intake.class, Lift.class, Shooter.class, Shovel.class, Turret.class};

    /** Waiting on CORE's QbTuning (handoffs-m5-super.md): all added at M5 INTEGRATE. */
    static final List<String> PENDING = Arrays.asList();

    private static String[] names(Class<?> c) throws ReflectiveOperationException {
        Field f = c.getDeclaredField("NAMES");
        f.setAccessible(true);
        return (String[]) f.get(null);
    }

    @Test
    public void everyNameResolves() throws ReflectiveOperationException {
        TuningShadow shadow = new TuningShadow(QbTuning.class);
        List<String> missing = new ArrayList<>();
        List<String> resolvedPending = new ArrayList<>();
        for (Class<?> c : CLASSES) {
            for (String n : names(c)) {
                boolean ok = shadow.slotOf(n, 0) >= 0;
                if (!ok && !PENDING.contains(n)) {
                    missing.add(c.getSimpleName() + ": " + n);
                }
                if (ok && PENDING.contains(n)) {
                    resolvedPending.add(n);
                }
            }
        }
        assertTrue("not in QbTuning: " + missing, missing.isEmpty());
        assertTrue("now in QbTuning, take off PENDING: " + resolvedPending, resolvedPending.isEmpty());
    }
}
