package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Webcam pipeline enable, and (AUTONOMY.md 5.3) the processor mode, its frame-rate cap, and the FLOWER column box the
 * loop projected for the FLOWER check.
 */
public final class WebcamOutputs {
    public static final int MODE_OFF = 0;
    public static final int MODE_MOUTH = 1;
    public static final int MODE_FIELD = 2;
    public static final int MODE_FLOWER_CHECK = 3;

    /** Run the pipeline. */
    public boolean enabled;
    /** {@link #MODE_OFF}, {@link #MODE_MOUTH}, {@link #MODE_FIELD}, or {@link #MODE_FLOWER_CHECK}. */
    public int mode;
    /** Frame-rate cap (frames per second; 0 = the processor's default). */
    public int fpsCap;
    /** The FLOWER the box is for (-1 = none). */
    public int flowerKey = -1;
    /** The FLOWER column box in the image: center x, y, width, height (px). */
    public double flowerBoxX;
    public double flowerBoxY;
    public double flowerBoxW;
    public double flowerBoxH;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(enabled);
        r.putInt(mode);
        r.putInt(fpsCap);
        r.putInt(flowerKey);
        r.putDouble(flowerBoxX);
        r.putDouble(flowerBoxY);
        r.putDouble(flowerBoxW);
        r.putDouble(flowerBoxH);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        enabled = r.getBool();
        mode = r.getInt();
        fpsCap = r.getInt();
        flowerKey = r.getInt();
        flowerBoxX = r.getDouble();
        flowerBoxY = r.getDouble();
        flowerBoxW = r.getDouble();
        flowerBoxH = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        enabled = false;
        mode = MODE_OFF;
        fpsCap = 0;
        flowerKey = -1;
        flowerBoxX = 0.0;
        flowerBoxY = 0.0;
        flowerBoxW = 0.0;
        flowerBoxH = 0.0;
    }
}
