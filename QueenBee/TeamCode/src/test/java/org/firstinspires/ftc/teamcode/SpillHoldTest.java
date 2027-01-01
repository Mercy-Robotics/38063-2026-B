package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.junit.Test;

/** G409: a swing of our HIVE in the belief holds shots and intake while the balls fall. */
public class SpillHoldTest {
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();

    private void loops(Robot r, int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    @Test
    public void ourHiveStartingToSwingIsAFallingSpillForOneSecond() {
        Robot r = RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        Superstructure sup = (Superstructure) r.hooks().superstructure;
        HiveModel hives = r.localization().hives();
        loops(r, 3);
        for (int i = 0; i < 12; i++) {
            hives.reportFit(TagMap.HIVE_RED, HiveModel.FIT_AUD_UP, clock.nowNs());
            loops(r, 1);
        }
        assertFalse(sup.dock.hiveFalling);
        hives.reportFit(TagMap.HIVE_RED, HiveModel.FIT_NEITHER, clock.nowNs());
        loops(r, 1);
        assertTrue(sup.dock.hiveFalling);
        assertTrue("with no pose we may be under it", sup.dock.nearHive);
        loops(r, 60);
        assertFalse(sup.dock.hiveFalling);
    }
}
