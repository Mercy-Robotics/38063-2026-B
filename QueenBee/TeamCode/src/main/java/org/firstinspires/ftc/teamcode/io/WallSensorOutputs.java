package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Front REV 2m pacing: armed only near a wall or FLOWER. */
public final class WallSensorOutputs implements LogFields {
    public boolean frontArmed; // poll the front REV 2m in its slot
    public boolean docking; // poll every 2nd loop instead of every 3rd

    @Override
    public void write(LogRecord r) {
        r.putBool(frontArmed);
        r.putBool(docking);
    }

    @Override
    public void read(LogRecord r) {
        frontArmed = r.getBool();
        docking = r.getBool();
    }

    /** The safe default: nothing moves. */
    public void safe() {
        frontArmed = false;
        docking = false;
    }
}
