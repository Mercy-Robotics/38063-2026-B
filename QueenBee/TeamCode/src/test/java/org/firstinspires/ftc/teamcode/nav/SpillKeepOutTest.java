package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/** G409: where the robot may not be while our CELL spills. */
public class SpillKeepOutTest {
    private final SpillKeepOut k = new SpillKeepOut();
    private final double x = FieldConfig.HIVE_RED_CENTER_X_M;
    private final double mid = FieldConfig.FIELD_SIZE_M / 2.0;

    @Test
    public void itHoldsTheSideThatTipsUntilTheBallsAreDown() {
        k.update(1.0, true, true, false, false);
        k.update(1.5, true, true, true, false); // a mid-tip this short is the tags' glitch
        assertFalse(k.covers(x, mid - 1.0, 0.0));
        k.update(2.0, true, false, true, false); // it lasts, and the tags have flipped
        assertTrue(k.covers(x, mid - 1.0, 0.0));
        assertFalse("the other side is free", k.covers(x, mid + 1.0, 0.0));
        k.update(2.9, true, false, false, false);
        assertTrue(k.on());
        k.update(3.1, true, false, false, false);
        assertFalse(k.on());
    }

    @Test
    public void underItDrivesOutSidewaysAndBesideItStaysOut() {
        k.update(1.0, true, true, false, false);
        k.update(2.0, true, true, false, true); // our count says it is due
        double[] v = {0.0, 0.0};
        assertTrue(k.steer(x - 0.4, 0.3, Math.PI / 2.0, 0.0, v));
        assertTrue("toward the near side, not into the wall", v[0] < -0.5 && v[1] == 0.0);
        v[0] = -1.0; // driving west into it from outside
        v[1] = 0.5;
        assertTrue(k.steer(x + 1.5, mid - 0.9, Math.PI / 2.0, 1.5, v));
        assertTrue("only along the edge", v[0] == 0.0 && v[1] == 0.5);
        v[0] = 1.0; // away from it
        assertFalse(k.steer(x + 1.5, mid - 0.9, Math.PI / 2.0, 1.5, v));
    }
}
