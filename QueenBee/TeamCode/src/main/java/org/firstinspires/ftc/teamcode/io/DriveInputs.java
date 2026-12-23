package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Drive motor health only: the drive encoders are not wired (one port carries the turret Through Bore). */
public final class DriveInputs implements LogFields {
    public boolean connected; // every drive motor answered its last write
    public int faultCount; // caught SDK faults since INIT

    @Override
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putInt(faultCount);
    }

    @Override
    public void read(LogRecord r) {
        connected = r.getBool();
        faultCount = r.getInt();
    }
}
