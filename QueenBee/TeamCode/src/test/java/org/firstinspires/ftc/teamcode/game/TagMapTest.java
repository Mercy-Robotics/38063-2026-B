package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Test;

/**
 * The HIVE tag map (LOCALIZATION.md 8.1; M3-PLAN.md G5): all 16 tags in both tilt states, meters, FieldConfig only, the TIP
 * swap and normal flip, the blue half-turn image, unknown IDs refused, and zero allocation.
 */
public class TagMapTest {
    private static final double S = FieldConfig.FIELD_SIZE_M;
    private static final double HALF = 0.5 * S;
    private static final double EPS = 1e-12;

    private static double[] c(int id, boolean audUp) {
        double[] out = new double[3];
        assertTrue(TagMap.center(id, audUp, out));
        return out;
    }

    @Test
    public void sixteenTagsTwoHivesFourCells() {
        assertEquals(30, TagMap.ID_MIN);
        assertEquals(45, TagMap.ID_MAX);
        int mask = 0;
        int[] perCell = new int[4];
        for (int id = 30; id <= 45; id++) {
            assertTrue(TagMap.valid(id));
            mask |= TagMap.bit(id);
            perCell[TagMap.hiveOf(id) * 2 + TagMap.cellOf(id)]++;
        }
        assertEquals(0xFFFF, mask);
        for (int n : perCell) {
            assertEquals(4, n);
        }
        // The numbering of tag.idFirst: red rear, red audience, blue audience, blue rear.
        assertEquals(TagMap.HIVE_RED, TagMap.hiveOf(30));
        assertEquals(TagMap.CELL_REAR, TagMap.cellOf(30));
        assertEquals(TagMap.CELL_AUDIENCE, TagMap.cellOf(34));
        assertEquals(TagMap.HIVE_BLUE, TagMap.hiveOf(38));
        assertEquals(TagMap.CELL_AUDIENCE, TagMap.cellOf(38));
        assertEquals(TagMap.CELL_REAR, TagMap.cellOf(42));
        assertEquals(TagMap.HIVE_BLUE, TagMap.hiveOf(45));
    }

    @Test
    public void theFaceTiltIsAMeasureItem() {
        // M3 G6: hive.tagFaceTilt is a [MEASURE] planning placeholder (no manual basis), listed for Robot Check
        // (21 with hive.legSize, the sim's HIVE legs, added in the M3 integration; 24 with the three M4 shot keys
        // hive.cellOpeningSide, hive.cellOpeningTilt, and flower.topRingDepth, M4-PLAN 3.4; 25 with the sim view's
        // hive.halfSwing, MV-1a part 2).
        assertEquals(25, FieldConfig.UNMEASURED_COUNT);
        boolean listed = false;
        for (int i = 0; i < FieldConfig.UNMEASURED_COUNT; i++) {
            listed |= "hive.tagFaceTilt".equals(FieldConfig.unmeasuredKey(i));
        }
        assertTrue(listed);
    }

    @Test
    public void unknownIdsAreRefused() {
        double[] out = {7, 8, 9};
        for (int id : new int[]{-1, 0, 29, 46, 100}) {
            assertFalse(TagMap.valid(id));
            assertFalse(TagMap.center(id, true, out));
            assertFalse(TagMap.normal(id, false, out));
            assertEquals(TagMap.NONE, TagMap.hiveOf(id));
            assertEquals(TagMap.NONE, TagMap.cellOf(id));
            assertEquals(0, TagMap.bit(id));
            assertFalse(TagMap.isUpCell(id, true));
            assertFalse(TagMap.ownTag(id, Alliance.RED));
            assertTrue(Double.isNaN(TagMap.sigmaMapM(id, 0.005)));
        }
        assertEquals(7.0, out[0], 0.0); // untouched
        assertEquals(9.0, out[2], 0.0);
        assertEquals(0.005, TagMap.sigmaMapM(33, 0.005), 0.0);
    }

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
    }

    @Test
    public void redAudUpRowsFromFieldConfig() {
        double axis = FieldConfig.HIVE_RED_CENTER_X_M;
        double[] last = null;
        for (int id = 34; id <= 37; id++) {
            double[] p = c(id, true);
            assertTrue(TagMap.isUpCell(id, true));
            assertEquals(FieldConfig.HIVE_TAG_ROW_UP_Z_M, p[2], EPS);
            assertEquals(HALF - FieldConfig.HIVE_TAG_ROW_UP_OUT_M, p[1], EPS);
            if (last != null) {
                assertTrue(p[0] > last[0]); // audience CELL: IDs run toward +x
            }
            last = p;
        }
        assertEquals(axis - FieldConfig.TAG_OFFSET_ALONG_OUTER_M, c(34, true)[0], EPS);
        assertEquals(axis - FieldConfig.TAG_OFFSET_ALONG_INNER_M, c(35, true)[0], EPS);
        assertEquals(axis + FieldConfig.TAG_OFFSET_ALONG_INNER_M, c(36, true)[0], EPS);
        assertEquals(axis + FieldConfig.TAG_OFFSET_ALONG_OUTER_M, c(37, true)[0], EPS);
        // The rear CELL is down; its IDs run toward -x.
        double[] rear = c(30, true);
        assertFalse(TagMap.isUpCell(30, true));
        assertEquals(FieldConfig.HIVE_TAG_ROW_DOWN_Z_M, rear[2], EPS);
        assertEquals(HALF + FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M, rear[1], EPS);
        assertEquals(axis + FieldConfig.TAG_OFFSET_ALONG_OUTER_M, rear[0], EPS);
        assertEquals(axis - FieldConfig.TAG_OFFSET_ALONG_OUTER_M, c(33, true)[0], EPS);
    }

    @Test
    public void aTipSwapsUpAndDownForEveryTagOfThatHive() {
        for (int id = 30; id <= 45; id++) {
            double[] a = c(id, true);
            double[] r = c(id, false);
            assertEquals(a[0], r[0], EPS); // x never moves
            assertTrue(TagMap.isUpCell(id, true) != TagMap.isUpCell(id, false));
            boolean upWhenAud = TagMap.isUpCell(id, true);
            double upZ = FieldConfig.HIVE_TAG_ROW_UP_Z_M;
            double downZ = FieldConfig.HIVE_TAG_ROW_DOWN_Z_M;
            assertEquals(upWhenAud ? upZ : downZ, a[2], EPS);
            assertEquals(upWhenAud ? downZ : upZ, r[2], EPS);
            // A CELL's row stays on its own side of the pivot plane in both states.
            boolean audienceCell = TagMap.cellOf(id) == TagMap.CELL_AUDIENCE;
            assertEquals(audienceCell, a[1] < HALF);
            assertEquals(audienceCell, r[1] < HALF);
        }
        assertTrue(FieldConfig.HIVE_TAG_ROW_UP_Z_M > FieldConfig.HIVE_TAG_ROW_DOWN_Z_M);
    }

    @Test
    public void normalsAreUnitAndFlipWithTheTip() {
        double[] n = new double[3];
        for (int id = 30; id <= 45; id++) {
            for (boolean audUp : new boolean[]{true, false}) {
                assertTrue(TagMap.normal(id, audUp, n));
                assertEquals(1.0, Math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]), 1e-12);
                assertTrue(n[2] < 0.0); // the tags face down
            }
        }
        // Default tilt (0, a [MEASURE] placeholder): straight down.
        assertEquals(0.0, FieldConfig.HIVE_TAG_FACE_TILT_RAD, 0.0);
        assertTrue(TagMap.normal(35, true, n));
        assertEquals(-1.0, n[2], 0.0);
        // With a tilt the y sign follows the raised CELL and flips on a TIP; x stays 0.
        double t = StrictMath.toRadians(20.0);
        double[] aud = new double[3];
        double[] rear = new double[3];
        TagMap.normalForTilt(t, true, aud);
        TagMap.normalForTilt(t, false, rear);
        assertEquals(0.0, aud[0], 0.0);
        assertEquals(-StrictMath.sin(t), aud[1], EPS);
        assertEquals(StrictMath.sin(t), rear[1], EPS);
        assertEquals(aud[2], rear[2], 0.0);
        assertEquals(-StrictMath.cos(t), aud[2], EPS);
    }

    @Test
    public void blueIsTheHalfTurnImageOfRed() {
        double[] r = new double[3];
        double[] b = new double[3];
        double[] rn = new double[3];
        double[] bn = new double[3];
        for (int i = 0; i < 4; i++) {
            for (boolean audUp : new boolean[]{true, false}) {
                // Blue audience 38 + i is the image of red rear 30 + i; blue AUD UP is the image of red REAR UP.
                assertTrue(TagMap.center(30 + i, !audUp, r));
                assertTrue(TagMap.center(38 + i, audUp, b));
                assertEquals(S - r[0], b[0], 1e-9);
                assertEquals(S - r[1], b[1], 1e-9);
                assertEquals(r[2], b[2], EPS);
                // Blue rear 42 + i is the image of red audience 34 + i.
                assertTrue(TagMap.center(34 + i, !audUp, r));
                assertTrue(TagMap.center(42 + i, audUp, b));
                assertEquals(S - r[0], b[0], 1e-9);
                assertEquals(S - r[1], b[1], 1e-9);
                assertEquals(r[2], b[2], EPS);
                assertEquals(TagMap.isUpCell(34 + i, !audUp), TagMap.isUpCell(42 + i, audUp));
                // Normals turn with the half turn (y negates), for any tilt.
                double t = StrictMath.toRadians(15.0);
                TagMap.normalForTilt(t, !audUp, rn);
                TagMap.normalForTilt(t, audUp, bn);
                assertEquals(-rn[1], bn[1], EPS);
                assertEquals(rn[2], bn[2], EPS);
            }
        }
        // The blue audience CELL is on the audience side of the field (low y).
        assertTrue(c(38, true)[1] < HALF);
    }

    @Test
    public void lookupsAllocateNothing() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        final double[] out = new double[3];
        final double[] sink = new double[1];
        Runnable body = () -> {
            for (int id = 28; id <= 47; id++) {
                for (int k = 0; k < 2; k++) {
                    boolean audUp = k == 0;
                    if (TagMap.center(id, audUp, out)) {
                        sink[0] += out[0];
                    }
                    if (TagMap.normal(id, audUp, out)) {
                        sink[0] += out[2];
                    }
                    sink[0] += TagMap.bit(id) + TagMap.hiveOf(id) + TagMap.cellOf(id)
                            + (TagMap.isUpCell(id, audUp) ? 1 : 0) + (TagMap.ownTag(id, Alliance.BLUE) ? 1 : 0);
                }
            }
        };
        assertEquals("TagMap lookups allocate", 0L, meter.steadyState(body, 20, null));
    }
}
