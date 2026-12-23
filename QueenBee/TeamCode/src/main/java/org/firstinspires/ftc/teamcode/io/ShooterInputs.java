package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Flywheel (EH bulk read) and hood feedback (CH analog 2). */
public final class ShooterInputs implements LogFields {
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long wheelCounts;
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double wheelCountsPerS;
    public boolean wheelOverCurrent;
    @KineticInput(units = "V") public double hoodFeedbackV;
    public boolean connected;
    public long sampleNs; // EH bulk-read stamp

    @Override
    public void write(LogRecord r) {
        r.putLong(wheelCounts);
        r.putDouble(wheelCountsPerS);
        r.putBool(wheelOverCurrent);
        r.putDouble(hoodFeedbackV);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    @Override
    public void read(LogRecord r) {
        wheelCounts = r.getLong();
        wheelCountsPerS = r.getDouble();
        wheelOverCurrent = r.getBool();
        hoodFeedbackV = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
