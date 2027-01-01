package org.firstinspires.ftc.teamcode.io.hardware;

import android.graphics.Canvas;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;

/**
 * Finds POLLEN, red NECTAR, and blue NECTAR blobs, ROBOT SIGN boxes, the free-space scan, and the FLOWER column counts in
 * each 320 x 240 frame, and hands the raw pixels to the loop through a {@link Mailbox}. No field geometry here: the loop
 * places every pixel with the pose at the frame's capture time, so replay sees what the robot saw.
 * <p>
 * Runs on the VisionPortal thread; every Mat and array is made once. Budget 8 to 15 ms per frame [est, MEASURE FL-VIS-2];
 * the frame-rate cap skips frames to save hub CPU.
 */
public final class BallColorProcessor implements VisionProcessor {
    private final int W;
    private final int H;
    /** The image is upright but the camera lies on its side: each frame is turned first. */
    private final boolean onItsSide;
    /** Rows of obstacle in a column bin before it counts (tape and specks are thinner). */
    private static final int FREE_MIN_RUN = 4;
    /** Frames that learn the floor color at start, then one in this many re-learns it slowly. */
    private static final int FLOOR_LEARN_FRAMES = 30;
    private static final int FLOOR_RELEARN_EVERY = 30;
    /** Smallest component worth a look (px). */
    private static final int MIN_AREA_PX = 6;

    private final Mailbox<WebcamInputs> mailbox = new Mailbox<>(WebcamInputs::new);
    private final double horizonRow;
    private final double[] lutPollen;
    private final double[] lutNectar;
    private static final double SIGN_MIN_ASPECT = 1.7;
    private static final double SIGN_MAX_ASPECT = 4.5;
    /** YCrCb ranges of POLLEN, RED NECTAR, and BLUE NECTAR. */
    private static final Scalar[] LO = {new Scalar(70, 135, 0), new Scalar(30, 165, 60), new Scalar(20, 50, 150)};
    private static final Scalar[] HI = {new Scalar(255, 190, 95), new Scalar(210, 255, 135), new Scalar(210, 125, 255)};
    private static final Scalar GREEN_LO = scalar(PixelRules.PIPE_GREEN_LO);
    private static final Scalar GREEN_HI = scalar(PixelRules.PIPE_GREEN_HI);
    /** The narrowest floor color band (half width, YCrCb). */
    private static final double[] FLOOR_BAND = {40, 12, 12};

    private final Mat rgb;
    private final Mat ycc;
    private final Mat[] masks;
    private final Mat floor;
    private final Mat obstacle;
    private final Mat labels;
    private final Mat turned = new Mat();
    private final Mat stats = new Mat();
    private final Mat centroids = new Mat();
    private final Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3, 3));
    private final Scalar floorLo = new Scalar(0, 0, 0);
    private final Scalar floorHi = new Scalar(255, 255, 255);

    private final byte[] yccBytes;
    private final byte[] obstacleBytes;
    private final byte[] maskBytes;
    private final int[] labelInts;
    private final int[] stat = new int[5];
    private final double[] cls = new double[3];
    private final int[] ballBoxes = new int[4 * WebcamInputs.MAX_DETECTIONS];
    private final double[] floorStats = new double[6];
    private final double[] perColumn;

    // Loop-thread settings (volatile: written by applyOutputs, read here).
    private volatile int mode = WebcamOutputs.MODE_FIELD;
    private volatile int fpsCap;
    private volatile int boxKey = -1;
    private volatile double boxX;
    private volatile double boxY;
    private volatile double boxW;
    private volatile double boxH;

    /** This frame's FLOWER box (px). */
    private int boxLeft;
    private int boxTop;
    private int boxRight;
    private int boxBottom;

    private long frameKey;
    private long lastProcessedNs = Long.MIN_VALUE;
    private int floorFrames;

    public BallColorProcessor(CameraModel camera) {
        W = camera.widthPx();
        H = camera.heightPx();
        onItsSide = H > W;
        lutPollen = new double[H];
        lutNectar = new double[H];
        rgb = new Mat(H, W, CvType.CV_8UC3);
        ycc = new Mat(H, W, CvType.CV_8UC3);
        masks = new Mat[] {new Mat(H, W, CvType.CV_8UC1), new Mat(H, W, CvType.CV_8UC1),
            new Mat(H, W, CvType.CV_8UC1)};
        floor = new Mat(H, W, CvType.CV_8UC1);
        obstacle = new Mat(H, W, CvType.CV_8UC1);
        labels = new Mat(H, W, CvType.CV_32S);
        yccBytes = new byte[W * H * 3];
        obstacleBytes = new byte[W * H];
        maskBytes = new byte[W * H];
        labelInts = new int[W * H];
        perColumn = new double[W];
        horizonRow = camera.horizonRowPx();
        PixelRules.sizeTable(camera, FieldConfig.PIECE_POLLEN_DIAMETER_M, lutPollen);
        PixelRules.sizeTable(camera, FieldConfig.PIECE_NECTAR_DIAMETER_M, lutNectar);
    }

    public Mailbox<WebcamInputs> mailbox() {
        return mailbox;
    }

    /** Loop thread: the mode, the frame-rate cap, and the FLOWER box. */
    public void configure(int mode, int fpsCap, int key, double x, double y, double w, double h) {
        this.fpsCap = fpsCap;
        this.boxX = x;
        this.boxY = y;
        this.boxW = w;
        this.boxH = h;
        this.boxKey = key;
        this.mode = mode;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        // The size tables assume the camera model's size; the portal is built at that resolution.
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        int m = mode;
        if (m == WebcamOutputs.MODE_OFF) {
            return null;
        }
        int cap = fpsCap;
        if (cap > 0 && lastProcessedNs != Long.MIN_VALUE
                && captureTimeNanos - lastProcessedNs < 1_000_000_000L / cap) {
            return null;
        }
        if (frame.cols() != (onItsSide ? H : W) || frame.rows() != (onItsSide ? W : H)) {
            return null;
        }
        lastProcessedNs = captureTimeNanos;
        long t0 = System.nanoTime();
        Mat image = frame;
        if (onItsSide) {
            Core.rotate(frame, turned, Core.ROTATE_90_CLOCKWISE); // VERIFY on the robot: the floor is at the bottom
            image = turned;
        }
        if (image.channels() == 4) {
            Imgproc.cvtColor(image, rgb, Imgproc.COLOR_RGBA2RGB);
            Imgproc.cvtColor(rgb, ycc, Imgproc.COLOR_RGB2YCrCb);
        } else {
            Imgproc.cvtColor(image, ycc, Imgproc.COLOR_RGB2YCrCb);
        }
        WebcamInputs out = mailbox.writeSlot();
        PixelRules.clearFrame(out);
        out.flowerKey = boxKey;
        boxLeft = (int) (boxX - boxW / 2.0);
        boxTop = (int) (boxY - boxH / 2.0);
        boxRight = (int) (boxX + boxW / 2.0);
        boxBottom = (int) (boxY + boxH / 2.0);
        for (int c = 0; c < 3; c++) {
            Mat mask = masks[c];
            Core.inRange(ycc, LO[c], HI[c], mask);
            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);
            findBlobs(out, mask, c, m);
            if (out.flowerKey >= 0) {
                countFlowerPixels(out, mask, c);
            }
        }
        if (out.flowerKey >= 0) {
            findFlowerColumn(out);
        }
        if (m != WebcamOutputs.MODE_BALLS && (floorFrames < FLOOR_LEARN_FRAMES || floorFrames % FLOOR_RELEARN_EVERY == 0)) {
            learnFloor();
        }
        floorFrames++;
        if (m != WebcamOutputs.MODE_MOUTH && m != WebcamOutputs.MODE_BALLS && floorFrames > 3) {
            scanFreeSpace(out);
        }
        out.connected = true;
        out.captureNs = captureTimeNanos;
        out.frameKey = ++frameKey;
        out.procNs = System.nanoTime() - t0;
        mailbox.publish();
        return null;
    }

    /** Sorts the blobs of color {@code c} into FLOWER blobs, signs, and balls. */
    private void findBlobs(WebcamInputs out, Mat mask, int c, int m) {
        int n = Imgproc.connectedComponentsWithStats(mask, labels, stats, centroids, 8, CvType.CV_32S);
        double[] lut = c == 0 ? lutPollen : lutNectar;
        for (int label = 1; label < n; label++) {
            stats.get(label, 0, stat);
            int left = stat[0];
            int top = stat[1];
            int w = stat[2];
            int h = stat[3];
            int area = stat[4];
            if (area < MIN_AREA_PX) {
                continue;
            }
            if (c == 0 && out.flowerKey >= 0 && inFlowerBox(left + w / 2, top + h / 2)) {
                out.flowerBlobs++;
            }
            if (m != WebcamOutputs.MODE_MOUTH && c > 0
                    && PixelRules.isSign(w, h, area, SIGN_MIN_ASPECT, SIGN_MAX_ASPECT)
                    && !pinched(label, left, top, w, h)) {
                if (out.signCount < WebcamInputs.MAX_SIGNS) {
                    int s = out.signCount++;
                    out.signX[s] = left + w / 2.0;
                    out.signY[s] = top + h / 2.0;
                    out.signW[s] = w;
                    out.signH[s] = h;
                    out.signColor[s] = PixelRules.classOfMask(c);
                }
                continue;
            }
            int count = PixelRules.classifyBall(left, top, w, h, area, lut, horizonRow,
                    PixelRules.BALL_MIN_FILL, PixelRules.BALL_SIZE_TOL, cls);
            int d = count > 0 ? slotFor(out, area) : -1;
            if (d >= 0) {
                out.detX[d] = left + w / 2.0;
                out.detY[d] = top + h / 2.0;
                out.detW[d] = w;
                out.detH[d] = h;
                out.detClass[d] = PixelRules.classOfMask(c);
                out.detScore[d] = cls[PixelRules.OUT_SCORE];
                out.groupShape[d] = (int) cls[PixelRules.OUT_SHAPE];
                out.countEst[d] = count;
            }
        }
    }

    private boolean pinched(int label, int left, int top, int w, int h) {
        labels.get(0, 0, labelInts);
        return PixelRules.isPinched(labelInts, W, label, left, top, w, h);
    }

    private boolean inFlowerBox(int x, int y) {
        return x >= boxLeft && x <= boxRight && y >= boxTop && y <= boxBottom;
    }

    private void countFlowerPixels(WebcamInputs out, Mat mask, int c) {
        mask.get(0, 0, maskBytes);
        double half = 0.5 * PixelRules.FLOWER_MIDDLE * boxW;
        int px = PixelRules.countBox(maskBytes, W, H, (int) (boxX - half), boxTop, (int) (boxX + half), boxBottom);
        if (c == 0) {
            out.flowerYellowPx = px;
        } else if (c == 1) {
            out.flowerRedPx = px;
        } else {
            out.flowerBluePx = px;
        }
    }

    /** Green or yellow pipes and the POLLEN between them, as one column. */
    private void findFlowerColumn(WebcamInputs out) {
        Mat green = obstacle; // free until scanFreeSpace
        Core.inRange(ycc, GREEN_LO, GREEN_HI, green);
        Imgproc.morphologyEx(green, green, Imgproc.MORPH_OPEN, kernel);
        Core.bitwise_or(green, masks[0], green);
        green.get(0, 0, maskBytes);
        PixelRules.columns(maskBytes, W, H, boxLeft, boxTop, boxRight, boxBottom, perColumn);
        PixelRules.columnEdges(perColumn, out);
    }

    private static Scalar scalar(int[] c) {
        return new Scalar(c[0], c[1], c[2]);
    }

    /** Learns the floor color from the patch ahead: fast at the start, then slowly. */
    private void learnFloor() {
        ycc.get(0, 0, yccBytes);
        double rate = floorFrames == 0 ? 1.0 : floorFrames < FLOOR_LEARN_FRAMES ? 0.2 : 0.05;
        PixelRules.learnFloor(yccBytes, W, H, rate, floorStats);
        for (int k = 0; k < 3; k++) {
            double band = Math.max(FLOOR_BAND[k], 3.0 * floorStats[3 + k]);
            floorLo.val[k] = Math.max(0.0, floorStats[k] - band);
            floorHi.val[k] = Math.min(255.0, floorStats[k] + band);
        }
    }

    private void scanFreeSpace(WebcamInputs out) {
        for (int d = 0; d < out.count; d++) {
            ballBoxes[4 * d] = (int) (out.detX[d] - out.detW[d] / 2.0);
            ballBoxes[4 * d + 1] = (int) (out.detY[d] - out.detH[d] / 2.0);
            ballBoxes[4 * d + 2] = (int) (out.detX[d] + out.detW[d] / 2.0);
            ballBoxes[4 * d + 3] = (int) (out.detY[d] + out.detH[d] / 2.0);
        }
        Core.inRange(ycc, floorLo, floorHi, floor);
        Core.bitwise_not(floor, obstacle);
        obstacle.get(0, 0, obstacleBytes);
        PixelRules.freeScan(obstacleBytes, W, H, horizonRow, FREE_MIN_RUN, ballBoxes, out.count, out.freeRowPx);
        out.freeValid = true;
    }

    /** The detection slot for a blob of {@code area}: the next free one, or the smallest kept one if it is smaller. */
    private static int slotFor(WebcamInputs out, int area) {
        if (out.count < WebcamInputs.MAX_DETECTIONS) {
            return out.count++;
        }
        int smallest = -1;
        double a = area;
        for (int d = 0; d < out.count; d++) {
            double ad = out.detW[d] * out.detH[d];
            if (ad < a) {
                a = ad;
                smallest = d;
            }
        }
        return smallest;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx,
                            float scaleCanvasDensity, Object userContext) {
        // no live view (R704)
    }

    /** Frees the native Mats (at close). */
    public void release() {
        turned.release();
        rgb.release();
        ycc.release();
        for (Mat mk : masks) {
            mk.release();
        }
        floor.release();
        obstacle.release();
        labels.release();
        stats.release();
        centroids.release();
        kernel.release();
    }
}
