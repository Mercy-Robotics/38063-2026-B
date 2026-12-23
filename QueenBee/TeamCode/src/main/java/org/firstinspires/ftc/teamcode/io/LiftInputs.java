package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Lift readings from the EH bulk read. Raw counts; {@code LiftMachine} owns the zero. */
public final class LiftInputs implements LogFields {
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rawCounts;
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rawCountsPerS;
    public boolean overCurrent;
    public boolean connected; // the EH bulk read succeeded
    public long sampleNs; // EH bulk-read stamp

    @Override
    public void write(LogRecord r) {
        r.putLong(rawCounts);
        r.putDouble(rawCountsPerS);
        r.putBool(overCurrent);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    @Override
    public void read(LogRecord r) {
        rawCounts = r.getLong();
        rawCountsPerS = r.getDouble();
        overCurrent = r.getBool();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
