package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Indexer roller (EH bulk read), S1 Color V3 (CH I2C 1, read only while enabled), and S2 break-beam (CH digital 3)
 * (ARCHITECTURE.md 6.2, 10.3). The gate crank has no phase sensor (decision A6).
 */
public final class IndexerInputs {
    /** Roller encoder counts. */
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rollerCounts;
    /** Roller velocity (counts/s). */
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rollerCountsPerS;
    /** The roller motor's over-current bit. */
    public boolean overCurrent;
    /** S1 was read this loop. */
    public boolean s1Fresh;
    /** S1 raw red. */
    public int s1Red;
    /** S1 raw green. */
    public int s1Green;
    /** S1 raw blue. */
    public int s1Blue;
    /** S1 raw alpha (clear). */
    public int s1Alpha;
    /** S1 proximity distance (mm). */
    @KineticInput(units = "mm") public double s1DistMm;
    /** Measured duration of this loop's S1 read (ns; G13). */
    public long s1ReadNs;
    /** S2 beam broken (a ball staged). */
    public boolean s2Blocked;
    /** The EH bulk read succeeded. */
    public boolean connected;
    /** EH bulk-read stamp (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putLong(rollerCounts);
        r.putDouble(rollerCountsPerS);
        r.putBool(overCurrent);
        r.putBool(s1Fresh);
        r.putInt(s1Red);
        r.putInt(s1Green);
        r.putInt(s1Blue);
        r.putInt(s1Alpha);
        r.putDouble(s1DistMm);
        r.putLong(s1ReadNs);
        r.putBool(s2Blocked);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        rollerCounts = r.getLong();
        rollerCountsPerS = r.getDouble();
        overCurrent = r.getBool();
        s1Fresh = r.getBool();
        s1Red = r.getInt();
        s1Green = r.getInt();
        s1Blue = r.getInt();
        s1Alpha = r.getInt();
        s1DistMm = r.getDouble();
        s1ReadNs = r.getLong();
        s2Blocked = r.getBool();
        connected = r.getBool();
        sampleNs = r.getLong();
    }
}
