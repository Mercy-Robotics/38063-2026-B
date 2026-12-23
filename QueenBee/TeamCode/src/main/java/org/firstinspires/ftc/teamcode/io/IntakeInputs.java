package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Intake roller (EH bulk read) and the S3 laser (CH analog 0). */
public final class IntakeInputs implements LogFields {
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rollerCounts;
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rollerCountsPerS;
    public boolean overCurrent;
    @KineticInput(units = "V") public double s3V; // S3 laser
    public boolean connected;
    public long sampleNs; // EH bulk-read stamp

    @Override
    public void write(LogRecord r) {
        r.putLong(rollerCounts);
        r.putDouble(rollerCountsPerS);
        r.putBool(overCurrent);
        r.putDouble(s3V);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    @Override
    public void read(LogRecord r) {
        rollerCounts = r.getLong();
        rollerCountsPerS = r.getDouble();
        overCurrent = r.getBool();
        s3V = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
