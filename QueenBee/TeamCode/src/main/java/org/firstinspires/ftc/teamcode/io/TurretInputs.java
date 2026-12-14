package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Turret Through Bore (ARCHITECTURE.md 6.2, 6.5), read through {@code frontLeft}'s encoder port in the CH bulk read.
 * Raw counts as read (the hardware undoes the drive motor's direction first, M0-NOTES.md N30); the zero offset is
 * {@code TurretZero}'s (M5).
 */
public final class TurretInputs {
    /** Raw encoder counts. */
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rawCounts;
    /** Raw encoder velocity (counts/s). */
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rawCountsPerS;
    /** The bulk read carrying it succeeded. */
    public boolean connected;
    /** CH bulk-read stamp (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(rawCounts);
        r.putDouble(rawCountsPerS);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rawCounts = r.getLong();
        rawCountsPerS = r.getDouble();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
