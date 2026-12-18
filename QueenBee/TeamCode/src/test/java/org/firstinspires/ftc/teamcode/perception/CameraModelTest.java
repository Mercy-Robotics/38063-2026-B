package org.firstinspires.ftc.teamcode.perception;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

/**
 * AUTONOMY.md 5.3 and the perception research: the pinhole model round-trips, has its horizon where the pitch says, and
 * its range error for a 0.5 deg pitch error matches the research table (1 m: 3 cm, 2 m: 11 cm, 3 m: 25 cm) within 20 %.
 * The mount comes from the generated config; the pitch is the sim's 25 deg down.
 */
public class CameraModelTest {
    private static final double PITCH = Math.toRadians(25.0);
    private final CameraModel cam = CameraModel.fromConfigAtPitch(new TuningShadow(), PITCH);
    private final double[] xy = new double[2];
    private final double[] uv = new double[2];

    @Test
    public void pixelToFloorToPixelRoundTrips() {
        double rx = 1.3;
        double ry = 0.9;
        double h = 0.7;
        int checked = 0;
        for (double v = cam.horizonRowPx() + 3.0; v < CameraModel.HEIGHT_PX; v += 7.0) {
            for (double u = 0.0; u <= CameraModel.WIDTH_PX; u += 13.0) {
                if (v < 0.0) {
                    continue;
                }
                assertTrue(cam.pixelToFloor(u, v, 0.0, rx, ry, h, xy));
                assertTrue(cam.floorToPixel(xy[0], xy[1], 0.0, rx, ry, h, uv));
                assertEquals(u, uv[0], 1e-6);
                assertEquals(v, uv[1], 1e-6);
                checked++;
            }
        }
        assertTrue(checked > 100);
    }

    @Test
    public void theHorizonIsWhereThePitchPutsIt() {
        double expect = cam.cyPx() - cam.fyPx() * Math.tan(PITCH);
        assertEquals(expect, cam.horizonRowPx(), 1e-9);
        assertFalse("above the horizon never meets the floor", cam.pixelToFloor(160, expect - 1.0, 0.0, 1, 1, 0, xy));
        assertTrue(cam.pixelToFloor(160, expect + 1.0, 0.0, 1, 1, 0, xy));
        assertTrue("just under the horizon is far", cam.groundRangeAtRow(expect + 1.0, 0.0) > 10.0);
    }

    @Test
    public void ballSizeShrinksWithRangeAsThePinholeSays() {
        double r = FieldConfig.PIECE_POLLEN_DIAMETER_M / 2.0;
        for (double v = 60.0; v < 240.0; v += 30.0) {
            double d = cam.expectedDiameterPx(v, 2.0 * r);
            assertTrue(cam.pixelToFloorCs(cam.cxPx(), v, r, 0.0, 0.0, 1.0, 0.0, xy));
            double depth = cam.depthCs(xy[0], xy[1], r, 0.0, 0.0, 1.0, 0.0);
            assertEquals(cam.fxPx() * 2.0 * r / depth, d, 1e-6);
        }
        assertEquals(0.0, cam.expectedDiameterPx(cam.horizonRowPx() - 5.0, 2.0 * r), 0.0);
    }

    @Test
    public void rangeErrorPerHalfDegreeMatchesTheResearchTable() {
        double[] rangeM = {1.0, 2.0, 3.0};
        double[] tableM = {0.03, 0.11, 0.25};
        CameraModel tilted = CameraModel.fromConfigAtPitch(new TuningShadow(), PITCH + Math.toRadians(0.5));
        for (int k = 0; k < rangeM.length; k++) {
            double v = rowAtRange(cam, rangeM[k]);
            double err = Math.abs(cam.groundRangeAtRow(v, 0.0) - tilted.groundRangeAtRow(v, 0.0));
            System.out.printf("CAM range %.1f m: error %.3f m per 0.5 deg (table %.2f)%n", rangeM[k], err, tableM[k]);
            assertEquals("range " + rangeM[k], tableM[k], err, 0.2 * tableM[k]);
        }
    }

    @Test
    public void theInImageMarginIsInclusive() {
        assertTrue(CameraModel.inImage(4, 4, 4));
        assertFalse(CameraModel.inImage(3.9, 100, 4));
        assertFalse(CameraModel.inImage(100, CameraModel.HEIGHT_PX - 3.9, 4));
    }

    /** The image row (center column) whose floor ray lands {@code range} from the lens (bisection). */
    static double rowAtRange(CameraModel c, double range) {
        double lo = c.horizonRowPx() + 1e-6;
        double hi = 4000.0;
        for (int i = 0; i < 200; i++) {
            double mid = 0.5 * (lo + hi);
            if (c.groundRangeAtRow(mid, 0.0) > range) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return 0.5 * (lo + hi);
    }
}
