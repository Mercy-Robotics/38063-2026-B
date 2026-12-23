package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Limelight 3A result, copied from the SDK poller into preallocated arrays. The per-tag arrays are count-prefixed in the
 * log.
 */
public final class LimelightInputs implements LogFields {
    public static final int MAX_TAGS = 16;

    public boolean connected;
    public boolean valid; // the latest result is valid
    public long frameKey; // bits of the result timestamp; only equality is used
    public int pipeline;
    public long hubStampNs; // getControlHubTimeStampNanos()
    @KineticInput(units = "ms") public double stalenessMs;
    @KineticInput(units = "ms") public double captureLatencyMs;
    @KineticInput(units = "ms") public double targetingLatencyMs;
    public long readNs; // stamp of the copy
    public int tagCount; // 0 to MAX_TAGS
    public final int[] tagId = new int[MAX_TAGS];
    public final double[] txDeg = new double[MAX_TAGS];
    public final double[] tyDeg = new double[MAX_TAGS];
    public final double[] txNcDeg = new double[MAX_TAGS]; // no crosshair offset
    public final double[] tyNcDeg = new double[MAX_TAGS]; // no crosshair offset
    public final double[] taPct = new double[MAX_TAGS]; // area, % of the image
    public final double[] cornerX = new double[4 * MAX_TAGS]; // px; tag i is at 4i to 4i+3
    public final double[] cornerY = new double[4 * MAX_TAGS]; // px
    public final double[] stddevMt1 = new double[6]; // logging only
    public int botposeTagCount; // logging only
    public final double[] botpose = new double[6]; // logging only: x, y (m), yaw (rad), rest NaN

    @Override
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
        int n = LogRecord.clampCount(tagCount, MAX_TAGS);
        r.putInts(tagId, n);
        r.putDoubles(txDeg, n);
        r.putDoubles(tyDeg, n);
        r.putDoubles(txNcDeg, n);
        r.putDoubles(tyNcDeg, n);
        r.putDoubles(taPct, n);
        r.putDoubles(cornerX, 4 * n);
        r.putDoubles(cornerY, 4 * n);
        r.putDoubles(stddevMt1, 6);
        r.putInt(botposeTagCount);
        r.putDoubles(botpose, 6);
    }

    @Override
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
        r.getCounted(tagId, tagCount);
        r.getCounted(txDeg, tagCount);
        r.getCounted(tyDeg, tagCount);
        r.getCounted(txNcDeg, tagCount);
        r.getCounted(tyNcDeg, tagCount);
        r.getCounted(taPct, tagCount);
        r.getCounted(cornerX, 4 * tagCount);
        r.getCounted(cornerY, 4 * tagCount);
        r.getDoubles(stddevMt1, 6);
        botposeTagCount = r.getInt();
        r.getDoubles(botpose, 6);
    }
}
