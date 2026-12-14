package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Hub IMU (LOCALIZATION.md 5, 6.4, 6.5), plus the yaw rate and quaternion for the frozen and identity checks
 * (AUTO-SPIN.md 6.1). Paced: fresh only on its slot loops and during a burst.
 */
public final class ImuInputs {
    /** The last read did not throw. */
    public boolean connected;
    /** Read this loop. */
    public boolean fresh;
    /** This loop's read was a burst read (LOCALIZATION.md 6.5). */
    public boolean burst;
    /** Yaw (rad). */
    @KineticInput(units = "rad") public double yawRad;
    /** Pitch (rad). */
    @KineticInput(units = "rad") public double pitchRad;
    /** Roll (rad). */
    @KineticInput(units = "rad") public double rollRad;
    /** Yaw rate (rad/s). */
    @KineticInput(units = "rad/s") public double yawRateRadPerS;
    /** Orientation quaternion w (identity = 1, 0, 0, 0: a reset IMU). */
    public double quatW;
    /** Quaternion x. */
    public double quatX;
    /** Quaternion y. */
    public double quatY;
    /** Quaternion z. */
    public double quatZ;
    /** Stamp of the last read (ns). */
    public long sampleNs;
    /** Measured duration of this loop's read (ns; G13). */
    public long readNs;

    /** Writes every field in the fixed order. */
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

    /** Reads every field in the order {@link #write} wrote them. */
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
