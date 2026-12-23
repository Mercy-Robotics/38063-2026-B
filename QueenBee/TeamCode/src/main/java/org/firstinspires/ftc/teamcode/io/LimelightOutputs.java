package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Limelight pipeline selection. The SDK's switch is a blocking HTTP call (up to 15 s), so {@code LimelightIOHardware}
 * sends it only in INIT, paced and capped.
 */
public final class LimelightOutputs implements LogFields {
    public int pipeline = -1; // -1 = no change

    @Override
    public void write(LogRecord r) {
        r.putInt(pipeline);
    }

    @Override
    public void read(LogRecord r) {
        pipeline = r.getInt();
    }
}
