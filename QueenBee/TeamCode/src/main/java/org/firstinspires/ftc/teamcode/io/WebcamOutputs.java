package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Webcam pipeline enable, mode, frame-rate cap, and the FLOWER column box for the FLOWER check. */
public final class WebcamOutputs implements LogFields {
    public static final int MODE_OFF = 0;
    public static final int MODE_MOUTH = 1;
    public static final int MODE_FIELD = 2;
    public static final int MODE_FLOWER_CHECK = 3;
    /** Balls only: no floor scan (the rear webcam). */
    public static final int MODE_BALLS = 4;

    public boolean enabled;
    public int mode; // a MODE_ value
    public int fpsCap; // 0 = the processor's default
    public int flowerKey = -1; // the FLOWER the box is for (-1 = none)
    /** FLOWER box in the image: center x, y, width, height (px). */
    public double flowerBoxX;
    public double flowerBoxY;
    public double flowerBoxW;
    public double flowerBoxH;

    @Override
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

    @Override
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

    /** The safe default: nothing moves. */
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
