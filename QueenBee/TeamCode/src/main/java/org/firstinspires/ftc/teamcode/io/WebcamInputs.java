package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Front UVC webcam ball detections, up to 16, each with its group shape (ARCHITECTURE.md 6.2; AUTO-PLANNER.md 4.1,
 * 4.3). A later milestone: in M1 the hardware IO only reports {@code connected} (G23). Count-prefixed in the log.
 */
public final class WebcamInputs {
    public static final int MAX_DETECTIONS = 16;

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
