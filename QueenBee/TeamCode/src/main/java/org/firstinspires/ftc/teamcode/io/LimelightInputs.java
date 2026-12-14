package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Limelight 3A result, copied at step 3 into preallocated arrays (LOCALIZATION.md 5, exactly): frame key, the hub
 * stamp and latencies, up to 16 tags with id, tx, ty, no-crosshair tx and ty, area, and 4 corners; {@code stddevMt1},
 * {@code botposeTagCount}, and the Limelight's own botpose for logging only. Tag arrays are count-prefixed in the log.
 */
public final class LimelightInputs {
    public static final int MAX_TAGS = 16;

    /** The Limelight is connected. */
    public boolean connected;
    /** The latest result is valid. */
    @KineticInput(role = KineticRoles.VISION_VALID) public boolean valid;
    /** Result frame key ({@code getTimestamp()}, L1). */
    public long frameKey;
    /** Pipeline index of the result. */
    @KineticInput(role = KineticRoles.PIPELINE_INDEX) public int pipeline;
    /** {@code getControlHubTimeStampNanos()} (ns). */
    public long hubStampNs;
    /** Result staleness (ms). */
    @KineticInput(units = "ms") public double stalenessMs;
    /** Capture latency (ms). */
    @KineticInput(role = KineticRoles.LATENCY_MS, units = "ms") public double captureLatencyMs;
    /** Targeting latency (ms). */
    @KineticInput(units = "ms") public double targetingLatencyMs;
    /** Stamp of the copy (ns). */
    public long readNs;
    /** Tags in this result (0 to 16). */
    @KineticInput(role = KineticRoles.TAG_COUNT) public int tagCount;
    /** Per tag: fiducial id. */
    public final int[] tagId = new int[16];
    /** Per tag: tx (deg). */
    public final double[] txDeg = new double[16];
    /** Per tag: ty (deg). */
    public final double[] tyDeg = new double[16];
    /** Per tag: no-crosshair tx (deg, L2). */
    public final double[] txNcDeg = new double[16];
    /** Per tag: no-crosshair ty (deg, L2). */
    public final double[] tyNcDeg = new double[16];
    /** Per tag: area (% of image). */
    public final double[] taPct = new double[16];
    /** Per tag, 4 corners each: x (px), tag {@code i} at {@code 4i} to {@code 4i+3}. */
    public final double[] cornerX = new double[64];
    /** Per tag, 4 corners each: y (px). */
    public final double[] cornerY = new double[64];
    /** MegaTag1 standard deviations (logging only, L11). */
    public final double[] stddevMt1 = new double[6];
    /** Tags in the Limelight's own botpose (logging only). */
    public int botposeTagCount;
    /** The Limelight's own botpose: x, y, z (m), roll, pitch, yaw (deg); logging only. */
    public final double[] botpose = new double[6];

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putBool(valid);
        r.putLong(frameKey);
        r.putInt(pipeline);
        r.putLong(hubStampNs);
        r.putDouble(stalenessMs);
        r.putDouble(captureLatencyMs);
        r.putDouble(targetingLatencyMs);
        r.putLong(readNs);
        r.putInt(tagCount);
        r.putInts(tagId, clampCount(tagCount, 16));
        r.putDoubles(txDeg, clampCount(tagCount, 16));
        r.putDoubles(tyDeg, clampCount(tagCount, 16));
        r.putDoubles(txNcDeg, clampCount(tagCount, 16));
        r.putDoubles(tyNcDeg, clampCount(tagCount, 16));
        r.putDoubles(taPct, clampCount(tagCount, 16));
        r.putDoubles(cornerX, clampCount(tagCount, 16) * 4);
        r.putDoubles(cornerY, clampCount(tagCount, 16) * 4);
        r.putDoubles(stddevMt1, 6);
        r.putInt(botposeTagCount);
        r.putDoubles(botpose, 6);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        connected = r.getBool();
        valid = r.getBool();
        frameKey = r.getLong();
        pipeline = r.getInt();
        hubStampNs = r.getLong();
        stalenessMs = r.getDouble();
        captureLatencyMs = r.getDouble();
        targetingLatencyMs = r.getDouble();
        readNs = r.getLong();
        tagCount = r.getCount(MAX_TAGS);
        readCounted(r, tagId, clampCount(tagCount, 16));
        readCounted(r, txDeg, clampCount(tagCount, 16));
        readCounted(r, tyDeg, clampCount(tagCount, 16));
        readCounted(r, txNcDeg, clampCount(tagCount, 16));
        readCounted(r, tyNcDeg, clampCount(tagCount, 16));
        readCounted(r, taPct, clampCount(tagCount, 16));
        readCounted(r, cornerX, clampCount(tagCount, 16) * 4);
        readCounted(r, cornerY, clampCount(tagCount, 16) * 4);
        r.getDoubles(stddevMt1, 6);
        botposeTagCount = r.getInt();
        r.getDoubles(botpose, 6);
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
