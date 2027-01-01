package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * One webcam frame in raw pixels and counts (geometry runs on the loop thread from these, so it replays). The detection
 * arrays are count-prefixed in the log; the sign and free-space arrays are written whole.
 */
public final class WebcamInputs implements LogFields {
    public static final int MAX_DETECTIONS = 16;
    public static final int MAX_SIGNS = 4;
    public static final int FREE_BINS = 32;

    public static final int CLASS_NONE = 0;
    public static final int CLASS_POLLEN = 1;
    public static final int CLASS_NECTAR_RED = 2;
    public static final int CLASS_NECTAR_BLUE = 3;

    public boolean connected;
    public long frameKey;
    public long captureNs;
    public int count; // 0 to MAX_DETECTIONS
    public final double[] detX = new double[MAX_DETECTIONS]; // box center, px
    public final double[] detY = new double[MAX_DETECTIONS];
    public final double[] detW = new double[MAX_DETECTIONS]; // box size, px
    public final double[] detH = new double[MAX_DETECTIONS];
    public final int[] detClass = new int[MAX_DETECTIONS]; // a CLASS_ value
    public final double[] detScore = new double[MAX_DETECTIONS]; // 0 to 1
    public final int[] groupShape = new int[MAX_DETECTIONS]; // lane, cluster, or single
    public final int[] countEst = new int[MAX_DETECTIONS]; // estimated balls in the blob (touching balls merge)
    public long procNs; // processor time for this frame (0 = none)
    public int signCount; // ROBOT SIGN boxes
    public final double[] signX = new double[MAX_SIGNS]; // box center, px
    public final double[] signY = new double[MAX_SIGNS];
    public final double[] signW = new double[MAX_SIGNS]; // box size, px
    public final double[] signH = new double[MAX_SIGNS];
    public final int[] signColor = new int[MAX_SIGNS]; // CLASS_NECTAR_RED, CLASS_NECTAR_BLUE, or CLASS_NONE
    public boolean freeValid; // the free-space scan is valid this frame
    public final double[] freeRowPx = new double[FREE_BINS]; // lowest row that is neither floor nor ball (-1 = all floor)
    public int flowerKey = -1; // the FLOWER box these counts are for (-1 = none)
    public int flowerYellowPx;
    public int flowerRedPx;
    public int flowerBluePx;
    public int flowerBlobs;
    // the box's green and yellow pixels together (pipes and POLLEN): their count, and the columns 5% in from each side
    public int flowerColumnPx;
    public double flowerLeftU;
    public double flowerRightU;

    @Override
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putLong(frameKey);
        r.putLong(captureNs);
        r.putInt(count);
        int n = LogRecord.clampCount(count, MAX_DETECTIONS);
        r.putDoubles(detX, n);
        r.putDoubles(detY, n);
        r.putDoubles(detW, n);
        r.putDoubles(detH, n);
        r.putInts(detClass, n);
        r.putDoubles(detScore, n);
        r.putInts(groupShape, n);
        r.putInts(countEst, n);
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
        r.putInt(flowerColumnPx);
        r.putDouble(flowerLeftU);
        r.putDouble(flowerRightU);
    }

    @Override
    public void read(LogRecord r) {
        connected = r.getBool();
        frameKey = r.getLong();
        captureNs = r.getLong();
        count = r.getCount(MAX_DETECTIONS);
        r.getCounted(detX, count);
        r.getCounted(detY, count);
        r.getCounted(detW, count);
        r.getCounted(detH, count);
        r.getCounted(detClass, count);
        r.getCounted(detScore, count);
        r.getCounted(groupShape, count);
        r.getCounted(countEst, count);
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
        flowerColumnPx = r.getInt();
        flowerLeftU = r.getDouble();
        flowerRightU = r.getDouble();
    }
}
