package org.firstinspires.ftc.teamcode.nav;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/** G409: where the robot may not stop while our CELL spills. */
public class SpillKeepOutTest {
    private final SpillKeepOut k = new SpillKeepOut();
    private final double x = FieldConfig.HIVE_RED_CENTER_X_M;
    private final double mid = FieldConfig.FIELD_SIZE_M / 2.0;

    private void swing(boolean red) {
        k.update(1.0, red, true, false);
        k.update(1.5, red, true, true);
        k.update(2.0, red, true, true);
    }

    @Test
    public void itHoldsTheSideThatTipsUntilTheBallsAreDown() {
        k.update(1.0, true, true, false);
        k.update(1.5, true, true, true); // a mid-tip this short is the tags' glitch
        assertFalse(k.covers(x, mid - 1.0, 0.0));
        k.update(2.0, true, true, true);
        assertTrue(k.covers(x, mid - 1.0, 0.0));
        assertFalse("the other side is free", k.covers(x, mid + 1.0, 0.0));
        k.update(2.2, true, false, true); // the other CELL is up: the balls fall from now
        k.update(2.2 + SpillKeepOut.HOLD_S - 0.05, true, false, true);
        assertTrue(k.on());
        k.update(2.2 + SpillKeepOut.HOLD_S + 0.05, true, false, true);
        assertFalse(k.on());
    }

    @Test
    public void itDrivesThroughAndLeavesOnlyWhereItWouldStop() {
        swing(true);
        assertEquals("passing through", 0, k.wayOut(x - 0.4, 0.5, 0.0, false, 3.0, 3.0));
        assertEquals("holding", -1, k.wayOut(x - 0.4, 0.5, 0.0, true, 3.0, 3.0));
        assertEquals("the goal is under the balls too", 1, k.wayOut(x + 0.4, 0.5, 0.0, false, x, 0.8));
        k.stay(true);
        assertEquals("about to finish", 0, k.wayOut(x - 0.4, 0.5, 0.0, true, x, 0.8));
    }

    @Test
    public void blueUsesItsOwnHive() {
        swing(false);
        assertTrue(k.covers(FieldConfig.HIVE_BLUE_CENTER_X_M, mid - 1.0, 0.0));
        assertFalse(k.covers(FieldConfig.HIVE_RED_CENTER_X_M - 0.8, mid - 1.0, 0.0));
    }
}
