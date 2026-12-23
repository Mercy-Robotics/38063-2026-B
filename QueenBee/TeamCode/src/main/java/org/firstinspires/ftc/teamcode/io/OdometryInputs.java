package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** One Pinpoint read per loop. Raw values in the Pinpoint frame; the subsystem converts. */
public final class OdometryInputs implements LogFields {
    /** Device status, in the SDK driver's order [VERIFY against SDK 12.0 {@code DeviceStatus}]. */
    public enum Status {
        NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED,
        FAULT_IMU_RUNAWAY, FAULT_BAD_READ;

        /** A device fault (a pod or the IMU), not a failed read. */
        public boolean isPodFault() {
            return this == FAULT_X_POD_NOT_DETECTED || this == FAULT_Y_POD_NOT_DETECTED || this == FAULT_NO_PODS_DETECTED
                    || this == FAULT_IMU_RUNAWAY;
        }
    }

    private static final Status[] STATUS_VALUES = Status.values();

    public boolean connected; // the last read did not throw
    public Status status = Status.NOT_READY;
    public double deviceHz; // the Pinpoint's own update rate
    @KineticInput(units = "mm") public double xMm;
    @KineticInput(units = "mm") public double yMm;
    @KineticInput(units = "rad") public double headingRad;
    @KineticInput(units = "mm/s") public double vxMmPerS;
    @KineticInput(units = "mm/s") public double vyMmPerS;
    @KineticInput(units = "rad/s") public double omegaRadPerS;
    public long sampleNs; // stamp right after the read
    public int xPodTicks;
    public int yPodTicks;
    public int deviceVersion; // firmware version; 0 until read
    public boolean crcOn;
    public boolean readbackValid; // the read-back below is from the last request
    public double readbackXOffsetMm;
    public double readbackYOffsetMm;
    public long readNs; // duration of this loop's read
    /** Reset and recalibrate writes that landed this OpMode: a change means the pose or heading was re-zeroed. */
    public int resetCount;

    @Override
    public void write(LogRecord r) {
        r.putBool(connected);
        r.putEnum(status);
        r.putDouble(deviceHz);
        r.putDouble(xMm);
        r.putDouble(yMm);
        r.putDouble(headingRad);
        r.putDouble(vxMmPerS);
        r.putDouble(vyMmPerS);
        r.putDouble(omegaRadPerS);
        r.putLong(sampleNs);
        r.putInt(xPodTicks);
        r.putInt(yPodTicks);
        r.putInt(deviceVersion);
        r.putBool(crcOn);
        r.putBool(readbackValid);
        r.putDouble(readbackXOffsetMm);
        r.putDouble(readbackYOffsetMm);
        r.putLong(readNs);
        r.putInt(resetCount);
    }

    @Override
    public void read(LogRecord r) {
        connected = r.getBool();
        status = r.getEnum(STATUS_VALUES, Status.NOT_READY);
        deviceHz = r.getDouble();
        xMm = r.getDouble();
        yMm = r.getDouble();
        headingRad = r.getDouble();
        vxMmPerS = r.getDouble();
        vyMmPerS = r.getDouble();
        omegaRadPerS = r.getDouble();
        sampleNs = r.getLong();
        xPodTicks = r.getInt();
        yPodTicks = r.getInt();
        deviceVersion = r.getInt();
        crcOn = r.getBool();
        readbackValid = r.getBool();
        readbackXOffsetMm = r.getDouble();
        readbackYOffsetMm = r.getDouble();
        readNs = r.getLong();
        resetCount = r.getInt();
    }
}
