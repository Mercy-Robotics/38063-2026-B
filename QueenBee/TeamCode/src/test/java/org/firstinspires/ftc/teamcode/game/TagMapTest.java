package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

/** The HIVE-state tag map and the own-alliance ID filter (decision 15). */
public class TagMapTest {
    private static final double C = FieldPoints.CENTER_IN;
    private static final double AXIS = FieldPoints.RED_HIVE_AXIS_X_IN;

    @Test
    public void ownAllianceFilter() {
        for (int id = 30; id <= 37; id++) {
            assertTrue(TagMap.ownTag(id, Alliance.RED));
            assertFalse(TagMap.ownTag(id, Alliance.BLUE));
        }
        for (int id = 38; id <= 45; id++) {
            assertTrue(TagMap.ownTag(id, Alliance.BLUE));
            assertFalse(TagMap.ownTag(id, Alliance.RED));
        }
        assertFalse(TagMap.ownTag(29, Alliance.RED));
        assertFalse(TagMap.ownTag(46, Alliance.BLUE));
        try {
            TagMap.position(40, Alliance.RED, true);
            fail("an opponent tag has no own position");
        } catch (IllegalArgumentException expected) {
            // ok
        }
    }

    @Test
    public void redAudienceCellUp() {
        double[] last = null;
        for (int id = 34; id <= 37; id++) {
            double[] p = TagMap.position(id, Alliance.RED, true);
            assertEquals(TagMap.UP_ROW_Z_IN, p[2], 1e-9);
            assertEquals(C - TagMap.UP_ROW_OUT_IN, p[1], 1e-9);
            assertTrue(TagMap.ownUpCellTag(id, Alliance.RED, true));
            if (last != null) {
                assertTrue(p[0] > last[0]);  // audience CELL: IDs run toward +x
            }
            last = p;
        }
        assertEquals(AXIS - TagMap.OFFSET_OUTER_IN, TagMap.position(34, Alliance.RED, true)[0], 1e-9);
        assertEquals(AXIS + TagMap.OFFSET_OUTER_IN, TagMap.position(37, Alliance.RED, true)[0], 1e-9);
        // The rear CELL is down.
        double[] rear = TagMap.position(30, Alliance.RED, true);
        assertEquals(TagMap.DOWN_ROW_Z_IN, rear[2], 1e-9);
        assertEquals(C + TagMap.DOWN_ROW_OUT_IN, rear[1], 1e-9);
        assertEquals(AXIS + TagMap.OFFSET_OUTER_IN, rear[0], 1e-9);  // rear CELL: IDs run toward -x
        assertFalse(TagMap.ownUpCellTag(30, Alliance.RED, true));
    }

    @Test
    public void aTipMovesEveryTag() {
        double[] before = TagMap.position(35, Alliance.RED, true);
        double[] after = TagMap.position(35, Alliance.RED, false);
        assertEquals(TagMap.UP_ROW_Z_IN - TagMap.DOWN_ROW_Z_IN, before[2] - after[2], 1e-9);
        // The audience CELL's row stays on the audience side of the pivot plane, at each state's own offset.
        assertEquals(C - TagMap.UP_ROW_OUT_IN, before[1], 1e-9);
        assertEquals(C - TagMap.DOWN_ROW_OUT_IN, after[1], 1e-9);
        assertTrue(TagMap.UP_ROW_OUT_IN > 0.0 && TagMap.DOWN_ROW_OUT_IN > 0.0);
        assertTrue(before[1] < C && after[1] < C);
        // The rear CELL's row moves the other way (y above the pivot plane).
        assertTrue(TagMap.position(31, Alliance.RED, true)[1] > C);
        assertTrue(TagMap.ownUpCellTag(31, Alliance.RED, false));
    }

    @Test
    public void blueIsTheHalfTurnOfRed() {
        double s = FieldPoints.SIZE_IN;
        for (int i = 0; i < 4; i++) {
            for (boolean up : new boolean[]{true, false}) {
                // RED-frame audience-side CELL: red audience 34-37, blue rear 42-45.
                double[] r = TagMap.position(34 + i, Alliance.RED, up);
                double[] b = TagMap.position(42 + i, Alliance.BLUE, up);
                assertEquals(s - r[0], b[0], 1e-9);
                assertEquals(s - r[1], b[1], 1e-9);
                assertEquals(r[2], b[2], 1e-9);
                // Red rear 30-33 and blue audience 38-41.
                double[] r2 = TagMap.position(30 + i, Alliance.RED, up);
                double[] b2 = TagMap.position(38 + i, Alliance.BLUE, up);
                assertEquals(s - r2[0], b2[0], 1e-9);
                assertEquals(s - r2[1], b2[1], 1e-9);
            }
        }
        // The blue audience CELL is on the audience side of the field (low y).
        assertTrue(TagMap.position(38, Alliance.BLUE, true)[1] < C);
    }
}
