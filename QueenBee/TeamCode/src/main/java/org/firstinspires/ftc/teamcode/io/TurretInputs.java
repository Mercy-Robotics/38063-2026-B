package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Turret Through Bore from the CH bulk read. Raw counts; {@code TurretZero} owns the zero offset. */
public final class TurretInputs implements LogFields {
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rawCounts;
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rawCountsPerS;
    public boolean connected;
    public long sampleNs; // CH bulk-read stamp

    @Override
    public void write(LogRecord r) {
        r.putLong(rawCounts);
        r.putDouble(rawCountsPerS);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    @Override
    public void read(LogRecord r) {
        rawCounts = r.getLong();
        rawCountsPerS = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
