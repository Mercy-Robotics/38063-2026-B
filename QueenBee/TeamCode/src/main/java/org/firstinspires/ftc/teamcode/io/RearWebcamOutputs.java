package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The rear webcam's processor: on or off, and its frame-rate cap. */
public final class RearWebcamOutputs implements LogFields {
    /** Frames processed per second: more would take CPU from the front webcam [est, MEASURE]. */
    public static final int BALL_FPS = 10;

    public boolean enabled;
    public int ballFpsCap;

    @Override
    public void write(LogRecord r) {
        r.putBool(enabled);
        r.putInt(ballFpsCap);
    }

    @Override
    public void read(LogRecord r) {
        enabled = r.getBool();
        ballFpsCap = r.getInt();
    }

    public void safe() {
        enabled = false;
        ballFpsCap = 0;
    }
}
