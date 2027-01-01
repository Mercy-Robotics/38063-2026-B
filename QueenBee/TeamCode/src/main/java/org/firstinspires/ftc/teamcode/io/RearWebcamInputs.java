package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The rear webcam's state and its last frame. Not {@code present}: nothing else is read, logged, or used. */
public final class RearWebcamInputs implements LogFields {
    /** Configured, with a mount pose. */
    public boolean present;
    public boolean streaming;
    /** It did not stream, its frames stopped, or it slowed the front webcam: closed for the rest of the OpMode. */
    public boolean failed;
    public double fps;
    /** Like the front's; only the ball boxes are filled, in upright (portrait) pixels. */
    public final WebcamInputs balls = new WebcamInputs();

    @Override
    public void write(LogRecord r) {
        r.putBool(present);
        if (present) {
            r.putBool(streaming);
            r.putBool(failed);
            r.putDouble(fps);
            balls.write(r);
        }
    }

    @Override
    public void read(LogRecord r) {
        present = r.getBool();
        if (present) {
            streaming = r.getBool();
            failed = r.getBool();
            fps = r.getDouble();
            balls.read(r);
        }
    }
}
