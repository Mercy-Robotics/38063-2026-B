package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Front UVC webcam ball detections, up to 16, each with its group shape (ARCHITECTURE.md 6.2; AUTO-PLANNER.md 4.1,
 * 4.3). A later milestone: in M1 the hardware IO only reports {@code connected} (G23). Count-prefixed in the log.
 * <p>
 * AUTONOMY.md 5.3 adds, all raw pixels or counts from the processor (geometry runs on the loop thread from these, so it
 * replays): a count estimate per detection (touching balls merge into one blob), up to {@link #MAX_SIGNS} ROBOT SIGN
 * boxes, the {@link #FREE_BINS}-column free-space scan (the lowest non-floor pixel row per column bin), the FLOWER
 * column counts for the box the loop asked for, and the processor's time per frame. The sign and free-space arrays are
 * written whole (not count-prefixed).
 */
public final class WebcamInputs {
    public static final int MAX_DETECTIONS = 16;
    public static final int MAX_SIGNS = 4;
    public static final int FREE_BINS = 32;
    /** {@link #detClass} and {@link #signColor} ids. */
    public static final int CLASS_NONE = 0;
    public static final int CLASS_POLLEN = 1;
    public static final int CLASS_NECTAR_RED = 2;
    public static final int CLASS_NECTAR_BLUE = 3;

    /** The webcam is connected. */
    public boolean connected;
    /** Frame key of the detections. */
    public long frameKey;
    /** Capture stamp (ns). */
    public long captureNs;
    /** Detections (0 to 16). */
    public int count;
    /** Per detection: box center x (px). */
    public final double[] detX = new double[16];
    /** Per detection: box center y (px). */
    public final double[] detY = new double[16];
    /** Per detection: box width (px). */
    public final double[] detW = new double[16];
    /** Per detection: box height (px). */
    public final double[] detH = new double[16];
    /** Per detection: class id. */
    public final int[] detClass = new int[16];
    /** Per detection: score, 0 to 1. */
    public final double[] detScore = new double[16];
    /** Per detection: group shape id (lane, cluster, single). */
    public final int[] groupShape = new int[16];
    /** Per detection: estimated ball count in the blob (1 for a single ball). */
    public final int[] countEst = new int[16];
    /** Processor time for this frame (ns; 0 = none). */
    public long procNs;
    /** ROBOT SIGN boxes this frame (0 to 4). */
    public int signCount;
    /** Per sign: box center x, y, width, height (px). */
    public final double[] signX = new double[MAX_SIGNS];
    public final double[] signY = new double[MAX_SIGNS];
    public final double[] signW = new double[MAX_SIGNS];
    public final double[] signH = new double[MAX_SIGNS];
    /** Per sign: {@link #CLASS_NECTAR_RED} for a red sign, {@link #CLASS_NECTAR_BLUE} for a blue one, else none. */
    public final int[] signColor = new int[MAX_SIGNS];
    /** The free-space scan is valid this frame. */
    public boolean freeValid;
    /** Per column bin: the lowest image row (px from the top) that is neither floor nor a ball (-1 = all floor). */
    public final double[] freeRowPx = new double[FREE_BINS];
    /** The FLOWER box these counts are for ({@code WebcamOutputs.flowerKey}; -1 = none). */
    public int flowerKey = -1;
    /** Yellow, red, and blue pixels and round blobs inside the FLOWER box. */
    public int flowerYellowPx;
    public int flowerRedPx;
    public int flowerBluePx;
    public int flowerBlobs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putLong(frameKey);
        r.putLong(captureNs);
        r.putInt(count);
        r.putDoubles(detX, clampCount(count, 16));
        r.putDoubles(detY, clampCount(count, 16));
        r.putDoubles(detW, clampCount(count, 16));
        r.putDoubles(detH, clampCount(count, 16));
        r.putInts(detClass, clampCount(count, 16));
        r.putDoubles(detScore, clampCount(count, 16));
        r.putInts(groupShape, clampCount(count, 16));
        r.putInts(countEst, clampCount(count, 16));
        r.putLong(procNs);
        r.putInt(signCount);
        r.putDoubles(signX, MAX_SIGNS);
        r.putDoubles(signY, MAX_SIGNS);
        r.putDoubles(signW, MAX_SIGNS);
        r.putDoubles(signH, MAX_SIGNS);
        r.putInts(signColor, MAX_SIGNS);
        r.putBool(freeValid);
        r.putDoubles(freeRowPx, FREE_BINS);
        r.putInt(flowerKey);
        r.putInt(flowerYellowPx);
        r.putInt(flowerRedPx);
        r.putInt(flowerBluePx);
        r.putInt(flowerBlobs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        connected = r.getBool();
        frameKey = r.getLong();
        captureNs = r.getLong();
        count = r.getCount(MAX_DETECTIONS);
        readCounted(r, detX, clampCount(count, 16));
        readCounted(r, detY, clampCount(count, 16));
        readCounted(r, detW, clampCount(count, 16));
        readCounted(r, detH, clampCount(count, 16));
        readCounted(r, detClass, clampCount(count, 16));
        readCounted(r, detScore, clampCount(count, 16));
        readCounted(r, groupShape, clampCount(count, 16));
        readCounted(r, countEst, clampCount(count, 16));
        procNs = r.getLong();
        signCount = r.getInt();
        r.getDoubles(signX, MAX_SIGNS);
        r.getDoubles(signY, MAX_SIGNS);
        r.getDoubles(signW, MAX_SIGNS);
        r.getDoubles(signH, MAX_SIGNS);
        r.getInts(signColor, MAX_SIGNS);
        freeValid = r.getBool();
        r.getDoubles(freeRowPx, FREE_BINS);
        flowerKey = r.getInt();
        flowerYellowPx = r.getInt();
        flowerRedPx = r.getInt();
        flowerBluePx = r.getInt();
        flowerBlobs = r.getInt();
    }

    private static int clampCount(int n, int max) {
        return n < 0 ? 0 : Math.min(n, max);
    }

    /** Reads {@code n} live entries and zeroes the rest (a count-prefixed array). */
    private static void readCounted(LogRecord r, double[] a, int n) {
        r.getDoubles(a, n);
        for (int i = n; i < a.length; i++) {
            a[i] = 0.0;
        }
    }

    /** Reads {@code n} live entries and zeroes the rest (a count-prefixed array). */
    private static void readCounted(LogRecord r, int[] a, int n) {
        r.getInts(a, n);
        for (int i = n; i < a.length; i++) {
            a[i] = 0;
        }
    }
}
