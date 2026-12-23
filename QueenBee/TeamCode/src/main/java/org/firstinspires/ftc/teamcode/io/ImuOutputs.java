package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Hub IMU requests. */
public final class ImuOutputs implements LogFields {
    public boolean burstRequested; // read every loop while true
    public boolean requestReinit; // re-initialize the IMU in its next slot
    public boolean fastHeading; // pace the read every 5th loop (AUTO running or IMU heading mode)

    @Override
    public void write(LogRecord r) {
        r.putBool(burstRequested);
        r.putBool(requestReinit);
        r.putBool(fastHeading);
    }

    @Override
    public void read(LogRecord r) {
        burstRequested = r.getBool();
        requestReinit = r.getBool();
        fastHeading = r.getBool();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        burstRequested = false;
        requestReinit = false;
        fastHeading = false;
    }

    public void copyFrom(ImuOutputs o) {
        burstRequested = o.burstRequested;
        requestReinit = o.requestReinit;
        fastHeading = o.fastHeading;
    }
}
