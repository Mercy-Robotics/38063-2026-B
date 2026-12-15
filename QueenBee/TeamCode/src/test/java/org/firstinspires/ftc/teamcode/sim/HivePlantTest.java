package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/**
 * The HIVE plant (M3-PLAN.md 1.2 "Plants"; LOCALIZATION.md 8.1 and 18.2 item 3): the 16 tags sit where the
 * {@code FieldConfig} rows put them for each tilt state, the blue HIVE is the half-turn image of the red one, and a
 * TIP moves the tags smoothly through its swing and settle window, after which they sit in the other state.
 */
public class HivePlantTest {
    private static final double L = FieldConfig.FIELD_SIZE_M;
    private static final double MID = L / 2.0;
    private static final long S = 1_000_000_000L;

    private final double[] c = new double[3];
    private final double[] n = new double[3];

    private static double along(int slot) {
        return slot == 0 ? -FieldConfig.TAG_OFFSET_ALONG_OUTER_M : slot == 1 ? -FieldConfig.TAG_OFFSET_ALONG_INNER_M
                : slot == 2 ? FieldConfig.TAG_OFFSET_ALONG_INNER_M : FieldConfig.TAG_OFFSET_ALONG_OUTER_M;
    }

    /** The red HIVE by the LOCALIZATION.md 8.1 table, written out here on its own. */
    private static double[] redExpected(int id, boolean audUp) {
        boolean aud = id >= FieldConfig.TAG_ID_FIRST_RED_AUDIENCE;
        int slot = aud ? id - FieldConfig.TAG_ID_FIRST_RED_AUDIENCE : id - FieldConfig.TAG_ID_FIRST_RED_REAR;
        boolean up = aud == audUp;
        double out = up ? FieldConfig.HIVE_TAG_ROW_UP_OUT_M : FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M;
        double z = up ? FieldConfig.HIVE_TAG_ROW_UP_Z_M : FieldConfig.HIVE_TAG_ROW_DOWN_Z_M;
        double x = FieldConfig.HIVE_RED_CENTER_X_M + (aud ? along(slot) : -along(slot));
        double y = aud ? MID - out : MID + out;
        return new double[]{x, y, z};
    }

    @Test
    public void redTagsSitOnTheirRowsInEachState() {
        for (boolean audUp : new boolean[]{true, false}) {
            HivePlant h = new HivePlant(audUp, true);
            for (int id = 30; id <= 37; id++) {
                assertTrue(h.tagPose(id, 0L, c, n));
                double[] e = redExpected(id, audUp);
                assertEquals("x of " + id, e[0], c[0], 1e-9);
                assertEquals("y of " + id, e[1], c[1], 1e-9);
                assertEquals("z of " + id, e[2], c[2], 1e-9);
                assertEquals(HivePlant.RED, HivePlant.hiveOf(id));
                assertEquals("the face points down", -1.0, n[2], 1e-9);
            }
        }
    }

    @Test
    public void blueIsTheHalfTurnImageOfRed() {
        // Red AUD UP maps onto blue REAR UP: red audience slot k <-> blue rear slot k, red rear <-> blue audience.
        HivePlant h = new HivePlant(true, false);
        double[] red = new double[3];
        double[] rn = new double[3];
        for (int k = 0; k < 4; k++) {
            h.tagPose(FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + k, 0L, red, rn);
            h.tagPose(FieldConfig.TAG_ID_FIRST_BLUE_REAR + k, 0L, c, n);
            assertEquals(L - red[0], c[0], 1e-9);
            assertEquals(L - red[1], c[1], 1e-9);
            assertEquals(red[2], c[2], 1e-9);
            assertEquals("normals mirror in y", -rn[1], n[1], 1e-12);
            h.tagPose(FieldConfig.TAG_ID_FIRST_RED_REAR + k, 0L, red, rn);
            h.tagPose(FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE + k, 0L, c, n);
            assertEquals(L - red[0], c[0], 1e-9);
            assertEquals(L - red[1], c[1], 1e-9);
            assertEquals(red[2], c[2], 1e-9);
            assertEquals(HivePlant.BLUE, HivePlant.hiveOf(FieldConfig.TAG_ID_FIRST_BLUE_AUDIENCE + k));
        }
        assertEquals(-1, HivePlant.hiveOf(29));
        assertEquals(-1, HivePlant.hiveOf(46));
        assertFalse(h.tagPose(12, 0L, c, n));
    }

    @Test
    public void tipMovesTheTagsThroughTheSwingAndSettlesInTheOtherState() {
        HivePlant h = new HivePlant(true, true);
        long tip = 2 * S;
        h.tip(HivePlant.RED, tip);
        int audTag = FieldConfig.TAG_ID_FIRST_RED_AUDIENCE + 1;
        double[] before = redExpected(audTag, true);
        double[] after = redExpected(audTag, false);

        assertTrue(h.audUpAt(HivePlant.RED, tip - 1));
        assertFalse(h.movingAt(HivePlant.RED, tip - 1));
        h.tagPose(audTag, tip - 1, c, n);
        assertEquals(before[2], c[2], 1e-9);

        long swing = (long) (HivePlant.SWING_S * S);
        long settle = (long) (HivePlant.SETTLE_S * S);
        // Mid-swing: moving, between the rows, and the state is still the old one until the swing ends.
        h.tagPose(audTag, tip + swing / 2, c, n);
        assertTrue(h.movingAt(HivePlant.RED, tip + swing / 2));
        assertTrue(h.audUpAt(HivePlant.RED, tip + swing / 2));
        assertTrue("between the rows: " + c[2], c[2] < before[2] - 0.05 && c[2] > after[2] + 0.05);
        assertTrue("the plate turns with the CELL mid-swing", Math.abs(n[1]) > 0.1);

        // After the swing: the new state, still moving while it settles.
        assertFalse(h.audUpAt(HivePlant.RED, tip + swing));
        assertTrue(h.movingAt(HivePlant.RED, tip + swing + settle - 1));
        h.tagPose(audTag, tip + swing + settle / 4, c, n);
        assertEquals("settling: within the wobble", after[2], c[2], 0.02);

        // Settled: exactly the other state's row; the other HIVE never moved.
        assertFalse(h.movingAt(HivePlant.RED, tip + swing + settle));
        h.tagPose(audTag, tip + swing + settle, c, n);
        assertEquals(after[0], c[0], 1e-9);
        assertEquals(after[1], c[1], 1e-9);
        assertEquals(after[2], c[2], 1e-9);
        assertFalse(h.movingAt(HivePlant.BLUE, tip + swing / 2));
        assertTrue(h.audUpAt(HivePlant.BLUE, tip + swing + settle));
    }

    @Test
    public void tagsMoveContinuouslyThroughATip() {
        HivePlant h = new HivePlant(true, true);
        h.tip(HivePlant.RED, S);
        double[] prev = new double[3];
        for (int id = 30; id <= 37; id++) {
            h.tagPose(id, S - 2_000_000L, prev, n);
            double maxStep = 0.0;
            for (long t = S; t < S + 3 * S; t += 2_000_000L) {
                h.tagPose(id, t, c, n);
                double d = StrictMath.sqrt((c[0] - prev[0]) * (c[0] - prev[0]) + (c[1] - prev[1]) * (c[1] - prev[1])
                        + (c[2] - prev[2]) * (c[2] - prev[2]));
                maxStep = Math.max(maxStep, d);
                System.arraycopy(c, 0, prev, 0, 3);
            }
            assertTrue("tag " + id + " never jumps (max " + maxStep + " m per 2 ms)", maxStep < 0.005);
        }
    }

    @Test
    public void twoTipsComeBack() {
        HivePlant h = new HivePlant(false, true);
        h.tip(HivePlant.RED, S);
        h.tip(HivePlant.RED, 5 * S);
        assertFalse(h.audUpAt(HivePlant.RED, 0L));
        assertTrue(h.audUpAt(HivePlant.RED, 4 * S));
        assertFalse(h.audUpAt(HivePlant.RED, 8 * S));
        int rear = FieldConfig.TAG_ID_FIRST_RED_REAR;
        h.tagPose(rear, 8 * S, c, n);
        assertEquals(redExpected(rear, false)[2], c[2], 1e-9);
    }
}
