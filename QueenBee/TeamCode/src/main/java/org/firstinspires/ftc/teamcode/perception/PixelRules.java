package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The webcam processor's pixel rules (AUTONOMY.md 5.3 steps 3 to 7), kept pure so they are tested on the desktop: blob
 * classification from connected-component stats (shape, fill, size versus image row, above the horizon), merged-ball
 * count estimates and group shapes, ROBOT SIGN boxes, the free-space column scan, box pixel counts, and the floor color
 * learned from the patch ahead. No field geometry: the size-versus-row tables come from {@link CameraModel} at INIT.
 * Static methods over caller-owned arrays; allocation-free.
 */
public final class PixelRules {
    private PixelRules() {
    }

    /** A single ball's box is at most this long over its short side. */
    public static final double SINGLE_MAX_ELONGATION = 1.6;
    /** A merged row of balls at least this elongated, wider than tall, is a lane. */
    public static final double LANE_MIN_ELONGATION = 2.5;
    /** A merged blob fills at least this share of its box. */
    public static final double MERGED_MIN_FILL = 0.40;
    /** A sign fills at least this share of its box (a solid rectangle with white digits). */
    public static final double SIGN_MIN_FILL = 0.65;
    /** Smallest sign width (px). */
    public static final int SIGN_MIN_W_PX = 8;
    /** Bottom-center patch (px) for the floor color: rows from the bottom, half width. */
    public static final int FLOOR_PATCH_ROWS = 16;
    public static final int FLOOR_PATCH_HALF_W = 30;

    /** {@link #classifyBall} outputs: [0] count estimate (0 = rejected), [1] group shape, [2] score. */
    public static final int OUT_COUNT = 0;
    public static final int OUT_SHAPE = 1;
    public static final int OUT_SCORE = 2;

    /**
     * Fills {@code lut[v]} with the expected diameter (px) of a ball of {@code diameterM} centered on image row v
     * (0 above the horizon). Setup only.
     */
    public static void sizeTable(CameraModel cam, double diameterM, double[] lut) {
        for (int v = 0; v < lut.length; v++) {
            lut[v] = cam.expectedDiameterPx(v + 0.5, diameterM);
        }
    }

    /**
     * Classifies one color blob as balls: box (left, top, w, h px), its pixel area, the expected diameter table of its
     * color, the horizon row, the minimum fill, and the size tolerance. Writes count, shape, and score into {@code out};
     * returns the count (0 = not a ball).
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

    /** True when a red or blue blob is a ROBOT SIGN box (solid, wide, at least {@link #SIGN_MIN_W_PX} wide). */
    public static boolean isSign(int w, int h, int area, double minAspect, double maxAspect) {
        if (w < SIGN_MIN_W_PX || h <= 0) {
            return false;
        }
        double aspect = (double) w / h;
        double fill = (double) area / ((double) w * h);
        return aspect >= minAspect && aspect <= maxAspect && fill >= SIGN_MIN_FILL;
    }

    /**
     * The free-space scan: per column bin, from the bottom row up to just below the horizon, the first run of
     * {@code minRun} rows in which at least half the bin's columns are obstacle pixels ({@code obstacle[v * w + u] != 0})
     * outside every ball box; that run's lowest row goes to {@code outRows[b]}, or -1 when the bin is floor to the top.
     * Ball boxes are {@code (x0, y0, x1, y1)} quadruples in {@code boxes}, {@code boxCount} of them; their pixels are
     * cleared in {@code obstacle} first (it is the caller's scratch copy), so the scan itself is one pass per bin.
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

    /**
     * Folds the bottom-center patch of a 3-channel YCrCb image ({@code ycc}, interleaved, width w, height h) into the
     * running floor color {@code stats} = (mean Y, Cr, Cb, std Y, Cr, Cb) with weight {@code alpha} (1 = replace).
     */
    public static void learnFloor(byte[] ycc, int w, int h, double alpha, double[] stats) {
        double[] s = stats;
        double sum0 = 0.0;
        double sum1 = 0.0;
        double sum2 = 0.0;
        double sq0 = 0.0;
        double sq1 = 0.0;
        double sq2 = 0.0;
        int n = 0;
        int v0 = Math.max(0, h - FLOOR_PATCH_ROWS - 4);
        int v1 = Math.max(0, h - 4);
        int u0 = Math.max(0, w / 2 - FLOOR_PATCH_HALF_W);
        int u1 = Math.min(w, w / 2 + FLOOR_PATCH_HALF_W);
        for (int v = v0; v < v1; v++) {
            for (int u = u0; u < u1; u++) {
                int i = 3 * (v * w + u);
                int a = ycc[i] & 0xFF;
                int b = ycc[i + 1] & 0xFF;
                int c = ycc[i + 2] & 0xFF;
                sum0 += a;
                sum1 += b;
                sum2 += c;
                sq0 += (double) a * a;
                sq1 += (double) b * b;
                sq2 += (double) c * c;
                n++;
            }
        }
        if (n == 0) {
            return;
        }
        double m0 = sum0 / n;
        double m1 = sum1 / n;
        double m2 = sum2 / n;
        double d0 = Math.sqrt(Math.max(0.0, sq0 / n - m0 * m0));
        double d1 = Math.sqrt(Math.max(0.0, sq1 / n - m1 * m1));
        double d2 = Math.sqrt(Math.max(0.0, sq2 / n - m2 * m2));
        s[0] += alpha * (m0 - s[0]);
        s[1] += alpha * (m1 - s[1]);
        s[2] += alpha * (m2 - s[2]);
        s[3] += alpha * (d0 - s[3]);
        s[4] += alpha * (d1 - s[4]);
        s[5] += alpha * (d2 - s[5]);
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
        for (int b = 0; b < WebcamInputs.FREE_BINS; b++) {
            f.freeRowPx[b] = -1.0;
        }
        for (int k = 0; k < WebcamInputs.MAX_SIGNS; k++) {
            f.signX[k] = 0.0;
            f.signY[k] = 0.0;
            f.signW[k] = 0.0;
            f.signH[k] = 0.0;
            f.signColor[k] = WebcamInputs.CLASS_NONE;
        }
        f.flowerKey = -1;
        f.flowerYellowPx = 0;
        f.flowerRedPx = 0;
        f.flowerBluePx = 0;
        f.flowerBlobs = 0;
    }

    /** Copies every field of {@code src} into {@code dst} (the loop's step-3 copy of a published frame). */
    public static void copyFrame(WebcamInputs src, WebcamInputs dst) {
        dst.connected = src.connected;
        dst.frameKey = src.frameKey;
        dst.captureNs = src.captureNs;
        dst.count = src.count;
        for (int k = 0; k < WebcamInputs.MAX_DETECTIONS; k++) {
            dst.detX[k] = src.detX[k];
            dst.detY[k] = src.detY[k];
            dst.detW[k] = src.detW[k];
            dst.detH[k] = src.detH[k];
            dst.detClass[k] = src.detClass[k];
            dst.detScore[k] = src.detScore[k];
            dst.groupShape[k] = src.groupShape[k];
            dst.countEst[k] = src.countEst[k];
        }
        dst.procNs = src.procNs;
        dst.signCount = src.signCount;
        for (int k = 0; k < WebcamInputs.MAX_SIGNS; k++) {
            dst.signX[k] = src.signX[k];
            dst.signY[k] = src.signY[k];
            dst.signW[k] = src.signW[k];
            dst.signH[k] = src.signH[k];
            dst.signColor[k] = src.signColor[k];
        }
        dst.freeValid = src.freeValid;
        for (int b = 0; b < WebcamInputs.FREE_BINS; b++) {
            dst.freeRowPx[b] = src.freeRowPx[b];
        }
        dst.flowerKey = src.flowerKey;
        dst.flowerYellowPx = src.flowerYellowPx;
        dst.flowerRedPx = src.flowerRedPx;
        dst.flowerBluePx = src.flowerBluePx;
        dst.flowerBlobs = src.flowerBlobs;
    }
}
