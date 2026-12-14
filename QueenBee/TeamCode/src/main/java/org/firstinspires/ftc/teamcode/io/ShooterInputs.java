package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Flywheel encoder and over-current bit (EH bulk read) and hood feedback (CH analog 2) (ARCHITECTURE.md 6.2, 5.3).
 */
public final class ShooterInputs {
    /** Flywheel encoder counts. */
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long wheelCounts;
    /** Flywheel velocity (counts/s). */
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double wheelCountsPerS;
    /** The motor's over-current bit from the bulk data (decision J1). */
    public boolean wheelOverCurrent;
    /** Hood Axon feedback (V). */
    @KineticInput(units = "V") public double hoodFeedbackV;
    /** The EH bulk read succeeded. */
    public boolean connected;
    /** EH bulk-read stamp (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(wheelCounts);
        r.putDouble(wheelCountsPerS);
        r.putBool(wheelOverCurrent);
        r.putDouble(hoodFeedbackV);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        wheelCounts = r.getLong();
        wheelCountsPerS = r.getDouble();
        wheelOverCurrent = r.getBool();
        hoodFeedbackV = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
