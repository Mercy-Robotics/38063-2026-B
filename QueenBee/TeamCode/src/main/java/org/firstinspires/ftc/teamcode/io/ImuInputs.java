package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** Hub IMU. Paced: fresh only on its slot loops and during a burst. */
public final class ImuInputs implements LogFields {
    public boolean connected; // the last read did not throw
    public boolean fresh; // read this loop
    public boolean burst; // this loop's read was a burst read
    @KineticInput(units = "rad") public double yawRad;
    @KineticInput(units = "rad") public double pitchRad;
    @KineticInput(units = "rad") public double rollRad;
    @KineticInput(units = "rad/s") public double yawRateRadPerS;
    public double quatW; // identity (1, 0, 0, 0) means a reset IMU
    public double quatX;
    public double quatY;
    public double quatZ;
    public long sampleNs; // stamp of the last read
    public long readNs; // duration of this loop's read

    @Override
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putBool(fresh);
        r.putBool(burst);
        r.putDouble(yawRad);
        r.putDouble(pitchRad);
        r.putDouble(rollRad);
        r.putDouble(yawRateRadPerS);
        r.putDouble(quatW);
        r.putDouble(quatX);
        r.putDouble(quatY);
        r.putDouble(quatZ);
        r.putLong(sampleNs);
        r.putLong(readNs);
    }

    @Override
    public void read(LogRecord r) {
        connected = r.getBool();
        fresh = r.getBool();
        burst = r.getBool();
        yawRad = r.getDouble();
        pitchRad = r.getDouble();
        rollRad = r.getDouble();
        yawRateRadPerS = r.getDouble();
        quatW = r.getDouble();
        quatX = r.getDouble();
        quatY = r.getDouble();
        quatZ = r.getDouble();
        sampleNs = r.getLong();
        readNs = r.getLong();
    }
}
