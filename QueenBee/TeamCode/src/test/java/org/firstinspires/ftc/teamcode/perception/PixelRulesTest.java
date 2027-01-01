package org.firstinspires.ftc.teamcode.perception;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** The webcam processor's pixel rules on made-up blobs and masks. */
public class PixelRulesTest {
    private final CameraModel cam = CameraModel.fromConfigAtPitch(Math.toRadians(25.0));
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
        java.util.Arrays.fill(m, (byte) 1);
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

    @Test
    public void aDiagonalRowOfFourIsFour() {
        double[] t = table();
        int v = 180;
        int d = (int) Math.round(t[v]);
        int side = (int) Math.round(d * (1.0 + 3.0 / Math.sqrt(2.0)));
        int area = (int) (4 * Math.PI / 4.0 * d * d);
        assertEquals(4, PixelRules.classifyBall(60, v - side / 2, side, side, area, t, cam.horizonRowPx(), 0.5, 0.45, out));
    }

    @Test
    public void columnEdgesAreTheOutermostPipes() {
        byte[] m = new byte[400];
        for (int v = 0; v < 4; v++) {
            m[100 * v + 20] = 1;
            m[100 * v + 60] = 1;
            m[100 * v + 95] = 1; // outside the box
        }
        double[] per = new double[100];
        WebcamInputs f = new WebcamInputs();
        PixelRules.columns(m, 100, 4, 0, 0, 80, 3, per);
        PixelRules.columnEdges(per, f);
        assertEquals(8, f.flowerColumnPx);
        assertEquals(20.0, f.flowerLeftU, 0.0);
        assertEquals(60.0, f.flowerRightU, 0.0);
    }

    private static boolean green(int r, int g, int b) {
        double y = 0.299 * r + 0.587 * g + 0.114 * b;
        double[] c = {y, 0.713 * (r - y) + 128.0, 0.564 * (b - y) + 128.0}; // OpenCV's RGB2YCrCb
        for (int k = 0; k < 3; k++) {
            if (c[k] < PixelRules.PIPE_GREEN_LO[k] || c[k] > PixelRules.PIPE_GREEN_HI[k]) {
                return false;
            }
        }
        return true;
    }

    @Test
    public void onlyGreenIsPipeGreen() {
        assertTrue("the pipe", green(95, 167, 61));
        assertTrue("in shade", green(38, 67, 25));
        assertTrue("in glare", green(150, 220, 115));
        assertFalse("floor", green(128, 128, 128));
        assertFalse("POLLEN", green(255, 239, 63));
        assertFalse("red", green(200, 30, 30));
        assertFalse("blue", green(30, 60, 200));
        assertFalse("teal", green(0, 128, 128));
        assertFalse("the top ring", green(255, 186, 82));
        assertFalse("white", green(247, 247, 247));
    }
}
