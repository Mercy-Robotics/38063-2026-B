package org.firstinspires.ftc.teamcode.perception;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The webcam processor's pixel rules, kept free of OpenCV so they run on the desktop. Static methods over caller-owned
 * arrays; allocation-free.
 */
public final class PixelRules {
    private PixelRules() {
    }

    /** A single ball's box is at most this long over its short side. */
    public static final double SINGLE_MAX_ELONGATION = 1.6;
    /** A merged row of balls at least this elongated, wider than tall, is a lane. */
    public static final double LANE_MIN_ELONGATION = 2.5;
    /** A merged blob fills at least this share of its box: 4 balls in a diagonal row fill 0.32. */
    public static final double MERGED_MIN_FILL = 0.30;
    /** A single ball fills at least this share of its box, and its size may be off by this share. */
    public static final double BALL_MIN_FILL = 0.5;
    public static final double BALL_SIZE_TOL = 0.45;
    /** The colors of a FLOWER box are counted in this middle share of its width: the POLLEN, and not the pipes beside it. */
    public static final double FLOWER_MIDDLE = 0.53;
    /** YCrCb range of a FLOWER's green pipes. Gray, white, yellow, red, blue, and teal are outside it. */
    public static final int[] PIPE_GREEN_LO = {25, 0, 50}; // MEASURE
    public static final int[] PIPE_GREEN_HI = {235, 119, 118}; // MEASURE
    private static final double EDGE_SHARE = 0.05;
    /** A sign fills at least this share of its box (a solid rectangle with white digits). */
    public static final double SIGN_MIN_FILL = 0.65;
    /** Smallest sign width (px). */
    public static final int SIGN_MIN_W_PX = 8;
    /** Bottom-center patch (px) for the floor color. */
    public static final int FLOOR_PATCH_ROWS = 16;
    public static final int FLOOR_PATCH_HALF_W = 30;

    /** {@link #classifyBall} outputs: [0] count estimate (0 = rejected), [1] group shape, [2] score. */
    public static final int OUT_COUNT = 0;
    public static final int OUT_SHAPE = 1;
    public static final int OUT_SCORE = 2;

    /**
     * Fills {@code lut[v]} with the expected diameter (px) of a ball of {@code diameterM} centered on image row v
     * (0 above the horizon).
     */
    public static void sizeTable(CameraModel cam, double diameterM, double[] lut) {
        for (int v = 0; v < lut.length; v++) {
            lut[v] = cam.expectedDiameterPx(v + 0.5, diameterM);
        }
    }

    /**
     * Classifies one color blob (box and pixel area, px) as balls; {@code lut} is its color's {@link #sizeTable}. Fills
     * {@code out} and returns the count (0 = not a ball).
     */
    public static int classifyBall(int left, int top, int w, int h, int area, double[] lut, double horizonRow,
                                   double minFill, double sizeTol, double[] out) {
        out[OUT_COUNT] = 0;
        out[OUT_SHAPE] = WorldView.GROUP_SINGLE;
        out[OUT_SCORE] = 0.0;
        if (w <= 0 || h <= 0 || area <= 0) {
            return 0;
        }
        double cy = top + h * 0.5;
        if (cy <= horizonRow + 1.0) {
            return 0; // above the horizon: walls, people, the HIVE, robot tops
        }
        int row = Math.max(0, Math.min(lut.length - 1, (int) cy));
        double d = lut[row];
        if (d <= 0.0) {
            return 0;
        }
        double shortSide = Math.min(w, h);
        double longSide = Math.max(w, h);
        double fill = (double) area / ((double) w * h);
        double disc = Math.PI / 4.0 * d * d;
        boolean shortOk = shortSide >= d * (1.0 - sizeTol) && shortSide <= d * (1.0 + sizeTol);
        int count;
        int shape;
        if (shortOk && longSide <= shortSide * SINGLE_MAX_ELONGATION) {
            if (fill < minFill) {
                return 0;
            }
            count = 1;
            shape = WorldView.GROUP_SINGLE;
        } else if (shortOk) {
            if (fill < MERGED_MIN_FILL) {
                return 0;
            }
            count = (int) Math.round(Math.max(area / disc, longSide / d));
            shape = w >= h && longSide >= shortSide * LANE_MIN_ELONGATION ? WorldView.GROUP_LANE
                    : WorldView.GROUP_CLUSTER;
        } else if (shortSide > d * (1.0 + sizeTol) && fill >= MERGED_MIN_FILL) {
            count = (int) Math.round(area / disc);
            shape = WorldView.GROUP_CLUSTER;
            if (count < 2) {
                return 0; // one blob too big for a ball and too small for a clump: a robot part or a sign
            }
        } else {
            return 0;
        }
        if (count < 1 || count > 4) {
            return 0; // more than 4 touching is a robot part, a bumper, or tape more often than a clump
        }
        out[OUT_COUNT] = count;
        out[OUT_SHAPE] = shape;
        out[OUT_SCORE] = Math.min(1.0, fill / 0.785);
        return count;
    }

    /** True when a red or blue blob is a ROBOT SIGN: a solid, wide box. */
    public static boolean isSign(int w, int h, int area, double minAspect, double maxAspect) {
        if (w < SIGN_MIN_W_PX || h <= 0) {
            return false;
        }
        double aspect = (double) w / h;
        double fill = (double) area / ((double) w * h);
        return aspect >= minAspect && aspect <= maxAspect && fill >= SIGN_MIN_FILL;
    }

    /**
     * True when the blob {@code label} (in {@code labels}, row-major, width {@code imageW}) narrows to under half its box
     * height somewhere between its ends: balls side by side are as wide and full as a sign, but pinch where they meet.
     */
    public static boolean isPinched(int[] labels, int imageW, int label, int left, int top, int w, int h) {
        for (int u = left + w / 8; u < left + w - w / 8; u++) {
            int first = -1;
            int last = -1;
            for (int v = top; v < top + h; v++) {
                if (labels[v * imageW + u] == label) {
                    first = first < 0 ? v : first;
                    last = v;
                }
            }
            if (first < 0 || 2 * (last - first + 1) < h) {
                return true;
            }
        }
        return false;
    }

    /**
     * Per column bin, from the bottom row up to just below the horizon, the lowest row of the first run of
     * {@code minRun} rows with at least half the bin's columns obstacle goes to {@code outRows[b]}, or -1 when all floor.
     * {@code boxes} are ball boxes (x0, y0, x1, y1); their pixels are cleared in {@code obstacle} first.
     */
    public static void freeScan(byte[] obstacle, int w, int h, double horizonRow, int minRun, int[] boxes,
                                int boxCount, double[] outRows) {
        for (int k = 0; k < boxCount; k++) {
            int i = 4 * k;
            int x0 = Math.max(0, boxes[i]);
            int y0 = Math.max(0, boxes[i + 1]);
            int x1 = Math.min(w - 1, boxes[i + 2]);
            int y1 = Math.min(h - 1, boxes[i + 3]);
            for (int v = y0; v <= y1; v++) {
                int base = v * w;
                for (int u = x0; u <= x1; u++) {
                    obstacle[base + u] = 0;
                }
            }
        }
        int bins = outRows.length;
        int top = Math.max(0, (int) Math.ceil(horizonRow + 2.0));
        for (int b = 0; b < bins; b++) {
            int u0 = b * w / bins;
            int u1 = (b + 1) * w / bins;
            int need = Math.max(1, (u1 - u0) / 2);
            int run = 0;
            int runStart = -1;
            outRows[b] = -1.0;
            for (int v = h - 1; v >= top; v--) {
                int hits = 0;
                int base = v * w;
                for (int u = u0; u < u1; u++) {
                    if (obstacle[base + u] != 0) {
                        hits++;
                    }
                }
                if (hits >= need) {
                    if (run == 0) {
                        runStart = v;
                    }
                    run++;
                    if (run >= minRun) {
                        outRows[b] = runStart;
                        break;
                    }
                } else {
                    run = 0;
                }
            }
        }
    }

    /** Nonzero pixels of {@code mask} (row-major, width w, height h) in the box x0..x1, y0..y1 (clipped). */
    public static int countBox(byte[] mask, int w, int h, int x0, int y0, int x1, int y1) {
        int a0 = Math.max(0, x0);
        int a1 = Math.min(w - 1, x1);
        int b0 = Math.max(0, y0);
        int b1 = Math.min(h - 1, y1);
        int n = 0;
        for (int v = b0; v <= b1; v++) {
            int base = v * w;
            for (int u = a0; u <= a1; u++) {
                if (mask[base + u] != 0) {
                    n++;
                }
            }
        }
        return n;
    }

    /** Counts the set pixels of a box in each image column. */
    public static void columns(byte[] mask, int w, int h, int x0, int y0, int x1, int y1, double[] perColumn) {
        Arrays.fill(perColumn, 0.0);
        for (int v = Math.max(0, y0); v <= Math.min(h - 1, y1); v++) {
            for (int u = Math.max(0, x0); u <= Math.min(w - 1, x1); u++) {
                if (mask[v * w + u] != 0) {
                    perColumn[u]++;
                }
            }
        }
    }

    /** Fills the FLOWER column of {@code f} from its pixels per image column: the count, and the columns 5% in. */
    public static void columnEdges(double[] perColumn, WebcamInputs f) {
        double all = 0.0;
        for (double c : perColumn) {
            all += c;
        }
        f.flowerColumnPx = (int) Math.round(all);
        double sum = 0.0;
        f.flowerLeftU = 0.0;
        f.flowerRightU = 0.0;
        for (int u = 0; u < perColumn.length; u++) {
            double next = sum + perColumn[u];
            if (sum <= EDGE_SHARE * all && next > EDGE_SHARE * all) {
                f.flowerLeftU = u;
            }
            if (sum < (1.0 - EDGE_SHARE) * all && next >= (1.0 - EDGE_SHARE) * all) {
                f.flowerRightU = u;
            }
            sum = next;
        }
    }

    /**
     * Folds the bottom-center patch of a 3-channel YCrCb image ({@code ycc}, interleaved, width w, height h) into the
     * running floor color {@code stats} = (mean Y, Cr, Cb, std Y, Cr, Cb) with weight {@code alpha} (1 = replace).
     */
    public static void learnFloor(byte[] ycc, int w, int h, double alpha, double[] stats) {
        int v0 = Math.max(0, h - FLOOR_PATCH_ROWS - 4);
        int v1 = Math.max(0, h - 4);
        int u0 = Math.max(0, w / 2 - FLOOR_PATCH_HALF_W);
        int u1 = Math.min(w, w / 2 + FLOOR_PATCH_HALF_W);
        int n = (v1 - v0) * (u1 - u0);
        if (n <= 0) {
            return;
        }
        for (int c = 0; c < 3; c++) {
            double sum = 0.0;
            double sq = 0.0;
            for (int v = v0; v < v1; v++) {
                for (int u = u0; u < u1; u++) {
                    int p = ycc[3 * (v * w + u) + c] & 0xFF;
                    sum += p;
                    sq += (double) p * p;
                }
            }
            double mean = sum / n;
            double std = Math.sqrt(Math.max(0.0, sq / n - mean * mean));
            stats[c] += alpha * (mean - stats[c]);
            stats[c + 3] += alpha * (std - stats[c + 3]);
        }
    }

    /** The class id ({@code WebcamInputs.CLASS_*}) of mask index 0 yellow, 1 red, 2 blue. */
    public static int classOfMask(int mask) {
        return mask == 0 ? WebcamInputs.CLASS_POLLEN : mask == 1 ? WebcamInputs.CLASS_NECTAR_RED
                : WebcamInputs.CLASS_NECTAR_BLUE;
    }

    /** Resets a frame's detection fields (not the stamps). */
    public static void clearFrame(WebcamInputs f) {
        f.count = 0;
        f.signCount = 0;
        f.freeValid = false;
        Arrays.fill(f.freeRowPx, -1.0);
        Arrays.fill(f.signX, 0.0);
        Arrays.fill(f.signY, 0.0);
        Arrays.fill(f.signW, 0.0);
        Arrays.fill(f.signH, 0.0);
        Arrays.fill(f.signColor, WebcamInputs.CLASS_NONE);
        f.flowerKey = -1;
        f.flowerYellowPx = 0;
        f.flowerColumnPx = 0;
        f.flowerLeftU = 0.0;
        f.flowerRightU = 0.0;
        f.flowerRedPx = 0;
        f.flowerBluePx = 0;
        f.flowerBlobs = 0;
    }

    /** Copies every field of {@code src} into {@code dst}. */
    public static void copyFrame(WebcamInputs src, WebcamInputs dst) {
        dst.connected = src.connected;
        dst.frameKey = src.frameKey;
        dst.captureNs = src.captureNs;
        dst.count = src.count;
        System.arraycopy(src.detX, 0, dst.detX, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.detY, 0, dst.detY, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.detW, 0, dst.detW, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.detH, 0, dst.detH, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.detClass, 0, dst.detClass, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.detScore, 0, dst.detScore, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.groupShape, 0, dst.groupShape, 0, WebcamInputs.MAX_DETECTIONS);
        System.arraycopy(src.countEst, 0, dst.countEst, 0, WebcamInputs.MAX_DETECTIONS);
        dst.procNs = src.procNs;
        dst.signCount = src.signCount;
        System.arraycopy(src.signX, 0, dst.signX, 0, WebcamInputs.MAX_SIGNS);
        System.arraycopy(src.signY, 0, dst.signY, 0, WebcamInputs.MAX_SIGNS);
        System.arraycopy(src.signW, 0, dst.signW, 0, WebcamInputs.MAX_SIGNS);
        System.arraycopy(src.signH, 0, dst.signH, 0, WebcamInputs.MAX_SIGNS);
        System.arraycopy(src.signColor, 0, dst.signColor, 0, WebcamInputs.MAX_SIGNS);
        dst.freeValid = src.freeValid;
        System.arraycopy(src.freeRowPx, 0, dst.freeRowPx, 0, WebcamInputs.FREE_BINS);
        dst.flowerKey = src.flowerKey;
        dst.flowerYellowPx = src.flowerYellowPx;
        dst.flowerColumnPx = src.flowerColumnPx;
        dst.flowerLeftU = src.flowerLeftU;
        dst.flowerRightU = src.flowerRightU;
        dst.flowerRedPx = src.flowerRedPx;
        dst.flowerBluePx = src.flowerBluePx;
        dst.flowerBlobs = src.flowerBlobs;
    }
}
