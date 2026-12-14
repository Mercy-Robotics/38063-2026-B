package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Lift encoder and over-current bit (EH bulk read) (ARCHITECTURE.md 6.2). Raw counts; the zero is {@code LiftMachine}'s.
 */
public final class LiftInputs {
    /** Raw encoder counts. */
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rawCounts;
    /** Raw encoder velocity (counts/s). */
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rawCountsPerS;
    /** The motor's over-current bit from the bulk data. */
    public boolean overCurrent;
    /** The EH bulk read succeeded. */
    public boolean connected;
    /** EH bulk-read stamp (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(rawCounts);
        r.putDouble(rawCountsPerS);
        r.putBool(overCurrent);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rawCounts = r.getLong();
        rawCountsPerS = r.getDouble();
        overCurrent = r.getBool();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
