package org.firstinspires.ftc.teamcode.perception;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/**
 * The processor's pure pixel rules (AUTONOMY.md 5.3 steps 3 to 7): ball blobs by shape, fill, and size versus row;
 * merged rows and clumps with their counts; nothing above the horizon; ROBOT SIGN boxes; the free-space column scan with
 * ball boxes cleared; box counts; the floor color.
 */
public class PixelRulesTest {
    private final CameraModel cam = CameraModel.fromConfigAtPitch(new TuningShadow(), Math.toRadians(25.0));
    private final double[] lut = new double[CameraModel.HEIGHT_PX];
    private final double[] out = new double[3];

    private double[] table() {
        PixelRules.sizeTable(cam, FieldConfig.PIECE_POLLEN_DIAMETER_M, lut);
        return lut;
    }

    @Test
    public void aBallSizedRoundBlobIsOneBall() {
        double[] t = table();
        int v = 180;
        int d = (int) Math.round(t[v]);
        int area = (int) (Math.PI / 4.0 * d * d);
        assertEquals(1, PixelRules.classifyBall(100, v - d / 2, d, d, area, t, cam.horizonRowPx(), 0.5, 0.45, out));
        assertEquals(WorldView.GROUP_SINGLE, (int) out[PixelRules.OUT_SHAPE]);
    }

    @Test
    public void aWideRowIsALaneOfItsCount() {
        double[] t = table();
        int v = 180;
        int d = (int) Math.round(t[v]);
        int w = 4 * d;
        int area = (int) (4 * Math.PI / 4.0 * d * d);
        assertEquals(4, PixelRules.classifyBall(60, v - d / 2, w, d, area, t, cam.horizonRowPx(), 0.5, 0.45, out));
        assertEquals(WorldView.GROUP_LANE, (int) out[PixelRules.OUT_SHAPE]);
    }

    @Test
    public void tooBigTooSmallHollowOrAboveTheHorizonIsNot() {
        double[] t = table();
        int v = 180;
        int d = (int) Math.round(t[v]);
        double hz = cam.horizonRowPx();
        assertEquals("a speck", 0, PixelRules.classifyBall(100, v, d / 3, d / 3, d * d / 12, t, hz, 0.5, 0.45, out));
        assertEquals("a ring (tape corner)", 0, PixelRules.classifyBall(100, v - d / 2, d, d, d * d / 5, t, hz, 0.5, 0.45,
                out));
        assertEquals("a vest above the walls", 0, PixelRules.classifyBall(100, (int) hz - 12, 8, 8, 50, t, hz, 0.5,
                0.45, out));
        assertEquals("a bumper-sized slab", 0, PixelRules.classifyBall(40, v - 3 * d, 12 * d, 6 * d, 60 * d * d, t, hz,
                0.5, 0.45, out));
    }

    @Test
    public void signsAreSolidWideBoxes() {
        assertTrue(PixelRules.isSign(30, 12, 300, 1.7, 4.5));
        assertFalse("square", PixelRules.isSign(20, 20, 380, 1.7, 4.5));
        assertFalse("hollow", PixelRules.isSign(30, 12, 150, 1.7, 4.5));
        assertFalse("tiny", PixelRules.isSign(6, 2, 12, 1.7, 4.5));
    }

    @Test
    public void theFreeScanFindsTheLowestObstacleRunAndIgnoresBalls() {
        int w = CameraModel.WIDTH_PX;
        int h = CameraModel.HEIGHT_PX;
        byte[] obstacle = new byte[w * h];
        // A robot in columns 100..159 from row 150 up; a "ball" blob in columns 0..19 rows 200..210.
        for (int v = 0; v <= 150; v++) {
            for (int u = 100; u < 160; u++) {
                obstacle[v * w + u] = 1;
            }
        }
        for (int v = 200; v <= 210; v++) {
            for (int u = 0; u < 20; u++) {
                obstacle[v * w + u] = 1;
            }
        }
        int[] boxes = {0, 200, 19, 210};
        double[] rows = new double[WebcamInputs.FREE_BINS];
        PixelRules.freeScan(obstacle, w, h, 10.0, 4, boxes, 1, rows);
        assertEquals("ball cleared: floor to the top", -1.0, rows[0], 0.0);
        assertEquals("robot bottom", 150.0, rows[10], 0.0);
        assertEquals(150.0, rows[15], 0.0);
        assertEquals(-1.0, rows[20], 0.0);
    }

    @Test
    public void boxCountsAreClipped() {
        int w = 10;
        int h = 10;
        byte[] m = new byte[w * h];
        for (int i = 0; i < m.length; i++) {
            m[i] = 1;
        }
        assertEquals(9, PixelRules.countBox(m, w, h, -5, -5, 2, 2));
        assertEquals(100, PixelRules.countBox(m, w, h, 0, 0, 99, 99));
    }

    @Test
    public void theFloorColorIsTheBottomPatch() {
        int w = CameraModel.WIDTH_PX;
        int h = CameraModel.HEIGHT_PX;
        byte[] ycc = new byte[w * h * 3];
        for (int i = 0; i < w * h; i++) {
            ycc[3 * i] = (byte) 70;
            ycc[3 * i + 1] = (byte) 128;
            ycc[3 * i + 2] = (byte) 120;
        }
        double[] s = new double[6];
        PixelRules.learnFloor(ycc, w, h, 1.0, s);
        assertEquals(70.0, s[0], 1e-9);
        assertEquals(128.0, s[1], 1e-9);
        assertEquals(120.0, s[2], 1e-9);
        assertEquals(0.0, s[3], 1e-6);
    }

    @Test
    public void copyFrameCopiesEveryField() {
        WebcamInputs a = new WebcamInputs();
        a.connected = true;
        a.frameKey = 7;
        a.captureNs = 99;
        a.count = 2;
        a.detX[1] = 3.5;
        a.countEst[1] = 3;
        a.signCount = 1;
        a.signColor[0] = WebcamInputs.CLASS_NECTAR_BLUE;
        a.freeValid = true;
        a.freeRowPx[31] = 120;
        a.flowerKey = 2;
        a.flowerYellowPx = 44;
        a.procNs = 5;
        WebcamInputs b = new WebcamInputs();
        PixelRules.copyFrame(a, b);
        assertEquals(7, b.frameKey);
        assertEquals(99, b.captureNs);
        assertEquals(3.5, b.detX[1], 0.0);
        assertEquals(3, b.countEst[1]);
        assertEquals(WebcamInputs.CLASS_NECTAR_BLUE, b.signColor[0]);
        assertEquals(120.0, b.freeRowPx[31], 0.0);
        assertEquals(2, b.flowerKey);
        assertEquals(44, b.flowerYellowPx);
        assertEquals(5, b.procNs);
    }
}
