package org.firstinspires.ftc.teamcode.io.hardware;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;

/**
 * The webcam color processor (AUTONOMY.md 5.3; lane B): one VisionPortal processor at 320 x 240 that finds POLLEN, red
 * NECTAR, and blue NECTAR blobs, ROBOT SIGN boxes, the 32-bin free-space scan, and the FLOWER column counts for the box
 * the loop asked for, and hands the raw pixels to the loop through a {@link Mailbox} (the lock-free triple buffer: the
 * seqlock hand-off of AUTONOMY.md 5.3 in the repo's wait-free form; every frame carries its sequence number as
 * {@code frameKey}). No field geometry here: the loop places every pixel with the pose at the frame's capture time, so
 * replay sees exactly what the robot saw.
 * <p>
 * Per frame, all into Mats and arrays made once: one color conversion to YCrCb, three {@code inRange} masks, one
 * morphological open each, {@code connectedComponentsWithStats} on each, the pure {@link PixelRules} on the stats (shape,
 * fill, size versus row from {@link CameraModel}, above the horizon), the floor mask for the free-space scan, and pixel
 * counts in the FLOWER box. No Java object is made per frame (no {@code findContours}, no SDK blob processor). Runs on
 * the VisionPortal thread; the frame-rate cap skips frames to save hub CPU (budget 8 to 15 ms per frame [est, MEASURE
 * FL-VIS-2]).
 */
public final class BallColorProcessor implements VisionProcessor {
    public static final int W = CameraModel.WIDTH_PX;
    public static final int H = CameraModel.HEIGHT_PX;
    /** Rows of obstacle in a column bin before it counts (tape and specks are thinner) [TUNE]. */
    public static final int FREE_MIN_RUN = 4;
    /** Frames that learn the floor color at start, then one in this many re-learns it slowly. */
    public static final int FLOOR_LEARN_FRAMES = 30;
    public static final int FLOOR_RELEARN_EVERY = 30;
    /** Smallest component worth a look (px). */
    public static final int MIN_AREA_PX = 6;

    private final Mailbox<WebcamInputs> mailbox = new Mailbox<>(WebcamInputs::new);
    private final double horizonRow;
    private final double[] lutPollen = new double[H];
    private final double[] lutNectar = new double[H];
    private final double minFill;
    private final double sizeTol;
    private final double signMinAspect;
    private final double signMaxAspect;
    private final double[] floorBand = new double[3];

    // Mats, made once.
    private final Mat rgb = new Mat(H, W, CvType.CV_8UC3);
    private final Mat ycc = new Mat(H, W, CvType.CV_8UC3);
    private final Mat[] masks = {new Mat(H, W, CvType.CV_8UC1), new Mat(H, W, CvType.CV_8UC1),
            new Mat(H, W, CvType.CV_8UC1)};
    private final Mat floor = new Mat(H, W, CvType.CV_8UC1);
    private final Mat obstacle = new Mat(H, W, CvType.CV_8UC1);
    private final Mat labels = new Mat(H, W, CvType.CV_32S);
    private final Mat stats = new Mat();
    private final Mat centroids = new Mat();
    private final Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3, 3));
    private final Scalar[] lo = new Scalar[3];
    private final Scalar[] hi = new Scalar[3];
    private final Scalar floorLo = new Scalar(0, 0, 0);
    private final Scalar floorHi = new Scalar(255, 255, 255);

    // Arrays, made once.
    private final byte[] yccBytes = new byte[W * H * 3];
    private final byte[] obstacleBytes = new byte[W * H];
    private final byte[] maskBytes = new byte[W * H];
    private final int[] stat = new int[5];
    private final double[] cls = new double[3];
    private final int[] ballBoxes = new int[4 * WebcamInputs.MAX_DETECTIONS];
    private final double[] floorStats = new double[6];

    // Loop-thread settings (volatile: written by applyOutputs, read here).
    private volatile int mode = WebcamOutputs.MODE_FIELD;
    private volatile int fpsCap;
    private volatile int boxKey = -1;
    private volatile double boxX;
    private volatile double boxY;
    private volatile double boxW;
    private volatile double boxH;

    private long frameKey;
    private long lastProcessedNs = Long.MIN_VALUE;
    private int floorFrames;

    /** A processor for {@code camera} (size tables, horizon) with the {@code Perception.*} tunables of {@code view}. */
    public BallColorProcessor(CameraModel camera, TuningView view) {
        horizonRow = camera.horizonRowPx();
        PixelRules.sizeTable(camera, FieldConfig.PIECE_POLLEN_DIAMETER_M, lutPollen);
        PixelRules.sizeTable(camera, FieldConfig.PIECE_NECTAR_DIAMETER_M, lutNectar);
        minFill = read(view, "Perception.BALL_MIN_FILL", 0, 0.5);
        sizeTol = read(view, "Perception.BALL_SIZE_TOL", 0, 0.45);
        signMinAspect = read(view, "Perception.SIGN_MIN_ASPECT", 0, 1.7);
        signMaxAspect = read(view, "Perception.SIGN_MAX_ASPECT", 0, 4.5);
        String[] loNames = {"Perception.POLLEN_YCRCB_LO", "Perception.RED_YCRCB_LO", "Perception.BLUE_YCRCB_LO"};
        String[] hiNames = {"Perception.POLLEN_YCRCB_HI", "Perception.RED_YCRCB_HI", "Perception.BLUE_YCRCB_HI"};
        double[][] loDef = {{90, 135, 0}, {30, 165, 60}, {20, 50, 150}};
        double[][] hiDef = {{255, 190, 95}, {210, 255, 135}, {210, 125, 255}};
        for (int m = 0; m < 3; m++) {
            lo[m] = new Scalar(read(view, loNames[m], 0, loDef[m][0]), read(view, loNames[m], 1, loDef[m][1]),
                    read(view, loNames[m], 2, loDef[m][2]));
            hi[m] = new Scalar(read(view, hiNames[m], 0, hiDef[m][0]), read(view, hiNames[m], 1, hiDef[m][1]),
                    read(view, hiNames[m], 2, hiDef[m][2]));
        }
        floorBand[0] = read(view, "Perception.FLOOR_BAND", 0, 40);
        floorBand[1] = read(view, "Perception.FLOOR_BAND", 1, 12);
        floorBand[2] = read(view, "Perception.FLOOR_BAND", 2, 12);
    }

    private static double read(TuningView view, String name, int element, double fallback) {
        int slot = view != null ? view.slotOf(name, element) : -1;
        return slot >= 0 ? view.getDouble(slot) : fallback;
    }

    /** The hand-off to the loop thread. */
    public Mailbox<WebcamInputs> mailbox() {
        return mailbox;
    }

    /** Loop thread: the mode, the frame-rate cap, and the FLOWER box (AUTONOMY.md 5.3 step 7). */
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
        // The size tables assume 320 x 240; the portal is built at that resolution.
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
        if (frame.cols() != W || frame.rows() != H) {
            return null;
        }
        lastProcessedNs = captureTimeNanos;
        long t0 = System.nanoTime();
        if (frame.channels() == 4) {
            Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
            Imgproc.cvtColor(rgb, ycc, Imgproc.COLOR_RGB2YCrCb);
        } else {
            Imgproc.cvtColor(frame, ycc, Imgproc.COLOR_RGB2YCrCb);
        }
        WebcamInputs out = mailbox.writeSlot();
        PixelRules.clearFrame(out);
        int boxes = 0;
        int key = boxKey;
        int bx0 = (int) (boxX - boxW / 2.0);
        int by0 = (int) (boxY - boxH / 2.0);
        int bx1 = (int) (boxX + boxW / 2.0);
        int by1 = (int) (boxY + boxH / 2.0);
        for (int c = 0; c < 3; c++) {
            Mat mask = masks[c];
            Core.inRange(ycc, lo[c], hi[c], mask);
            Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);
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
                if (c == 0 && key >= 0) {
                    int cx = left + w / 2;
                    int cy = top + h / 2;
                    if (cx >= bx0 && cx <= bx1 && cy >= by0 && cy <= by1) {
                        out.flowerBlobs++;
                    }
                }
                if (m != WebcamOutputs.MODE_MOUTH && c > 0
                        && PixelRules.isSign(w, h, area, signMinAspect, signMaxAspect)) {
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
                int count = PixelRules.classifyBall(left, top, w, h, area, lut, horizonRow, minFill, sizeTol, cls);
                if (count <= 0) {
                    continue;
                }
                int d = slotFor(out, area);
                if (d < 0) {
                    continue;
                }
                out.detX[d] = left + w / 2.0;
                out.detY[d] = top + h / 2.0;
                out.detW[d] = w;
                out.detH[d] = h;
                out.detClass[d] = PixelRules.classOfMask(c);
                out.detScore[d] = cls[PixelRules.OUT_SCORE];
                out.groupShape[d] = (int) cls[PixelRules.OUT_SHAPE];
                out.countEst[d] = count;
            }
            if (key >= 0) {
                mask.get(0, 0, maskBytes);
                int px = PixelRules.countBox(maskBytes, W, H, bx0, by0, bx1, by1);
                if (c == 0) {
                    out.flowerYellowPx = px;
                } else if (c == 1) {
                    out.flowerRedPx = px;
                } else {
                    out.flowerBluePx = px;
                }
            }
        }
        out.flowerKey = key;
        for (int d = 0; d < out.count; d++) {
            ballBoxes[4 * d] = (int) (out.detX[d] - out.detW[d] / 2.0);
            ballBoxes[4 * d + 1] = (int) (out.detY[d] - out.detH[d] / 2.0);
            ballBoxes[4 * d + 2] = (int) (out.detX[d] + out.detW[d] / 2.0);
            ballBoxes[4 * d + 3] = (int) (out.detY[d] + out.detH[d] / 2.0);
            boxes++;
        }
        // Floor color: learned from the patch ahead at start, then re-learned slowly.
        if (floorFrames < FLOOR_LEARN_FRAMES || floorFrames % FLOOR_RELEARN_EVERY == 0) {
            ycc.get(0, 0, yccBytes);
            PixelRules.learnFloor(yccBytes, W, H, floorFrames == 0 ? 1.0 : floorFrames < FLOOR_LEARN_FRAMES ? 0.2 : 0.05,
                    floorStats);
            for (int k = 0; k < 3; k++) {
                double band = Math.max(floorBand[k], 3.0 * floorStats[3 + k]);
                floorLo.val[k] = Math.max(0.0, floorStats[k] - band);
                floorHi.val[k] = Math.min(255.0, floorStats[k] + band);
            }
        }
        floorFrames++;
        if (m != WebcamOutputs.MODE_MOUTH && floorFrames > 3) {
            Core.inRange(ycc, floorLo, floorHi, floor);
            Core.bitwise_not(floor, obstacle);
            obstacle.get(0, 0, obstacleBytes);
            PixelRules.freeScan(obstacleBytes, W, H, horizonRow, FREE_MIN_RUN, ballBoxes, boxes, out.freeRowPx);
            out.freeValid = true;
        }
        out.connected = true;
        out.captureNs = captureTimeNanos;
        out.frameKey = ++frameKey;
        out.procNs = System.nanoTime() - t0;
        mailbox.publish();
        return null;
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
        // No live view in competition builds (R704); practice boxes go through Kinetic.vision("Front").
    }

    /** Frees the native Mats (at close). */
    public void release() {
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
