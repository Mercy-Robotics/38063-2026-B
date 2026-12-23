package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Indexer roller (EH bulk read), S1 color sensor (read only while enabled), and S2 break-beam. */
public final class IndexerInputs implements LogFields {
    @KineticInput(role = KineticRoles.POSITION, units = "counts") public long rollerCounts;
    @KineticInput(role = KineticRoles.VELOCITY, units = "counts/s") public double rollerCountsPerS;
    public boolean overCurrent;
    public boolean s1Fresh; // S1 was read this loop
    public int s1Red;
    public int s1Green;
    public int s1Blue;
    public int s1Alpha;
    @KineticInput(units = "mm") public double s1DistMm;
    public long s1ReadNs; // duration of this loop's S1 read
    public boolean s2Blocked; // beam broken: a ball is staged
    public boolean connected;
    public long sampleNs; // EH bulk-read stamp

    @Override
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

    @Override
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
