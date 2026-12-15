package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;
import com.kinetic.KineticRoles;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Pinpoint odometry (LOCALIZATION.md 5), plus the auto-spin fields (AUTO-SPIN.md 6.1 and 8; G8): pod ticks for the
 * still check, firmware version and CRC state, the settings read-back, the measured read time, and the count of landed
 * reset and recalibrate writes (M3 G4). One read per loop
 * (position, velocity, status, pods). Raw values in the Pinpoint frame; the subsystem converts.
 */
public final class OdometryInputs {
    /** Pinpoint device status, in the SDK driver's order [VERIFY against SDK 12.0 {@code DeviceStatus}]. */
    public enum Status {
        NOT_READY, READY, CALIBRATING, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_NO_PODS_DETECTED,
        FAULT_IMU_RUNAWAY, FAULT_BAD_READ;

        /** A device fault (a pod or the IMU), not a failed read: {@code PINPOINT_LOST} at once (LOCALIZATION.md 6.2). */
        public boolean isPodFault() {
            return this == FAULT_X_POD_NOT_DETECTED || this == FAULT_Y_POD_NOT_DETECTED || this == FAULT_NO_PODS_DETECTED
                    || this == FAULT_IMU_RUNAWAY;
        }
    }

    private static final Status[] STATUS_VALUES = Status.values();

    /** The last read did not throw. */
    public boolean connected;
    /** Device status as read; a NaN or zero read is still passed on as read (OdometryGuard, M3, judges it). */
    public Status status = Status.NOT_READY;
    /** The Pinpoint's own update rate (Hz). */
    public double deviceHz;
    /** Pinpoint-frame x (mm). */
    @KineticInput(role = KineticRoles.POSITION, units = "mm") public double xMm;
    /** Pinpoint-frame y (mm). */
    @KineticInput(units = "mm") public double yMm;
    /** Pinpoint-frame heading (rad). */
    @KineticInput(role = KineticRoles.HEADING, units = "rad") public double headingRad;
    /** Pinpoint-frame x velocity (mm/s). */
    @KineticInput(units = "mm/s") public double vxMmPerS;
    /** Pinpoint-frame y velocity (mm/s). */
    @KineticInput(units = "mm/s") public double vyMmPerS;
    /** Turn rate (rad/s). */
    @KineticInput(units = "rad/s") public double omegaRadPerS;
    /** Stamp right after the read (ns). */
    public long sampleNs;
    /** Raw x pod encoder ticks (GyroGuard still check, AUTO-SPIN 6.1). */
    public int xPodTicks;
    /** Raw y pod encoder ticks. */
    public int yPodTicks;
    /** Firmware version ({@code getDeviceVersion()}, read once); 0 until read. */
    public int deviceVersion;
    /** CRC error detection is on (only asked for at firmware 3 or newer). */
    public boolean crcOn;
    /** The settings read-back below is from this loop's request. */
    public boolean readbackValid;
    /** Read-back x pod offset (mm). */
    public double readbackXOffsetMm;
    /** Read-back y pod offset (mm). */
    public double readbackYOffsetMm;
    /** Measured duration of this loop's read (ns; G13, {@code I2C_SLOW_MS}). */
    public long readNs;
    /**
     * Reset and recalibrate writes that landed this OpMode ({@code resetPosAndIMU} plus {@code recalibrateIMU} calls that
     * returned without a throw; M1 R9, M3 G4). A change tells {@code StartAssert} and {@code QbLocalizer} that the
     * Pinpoint pose or heading was re-zeroed, even when a moving robot hides the jump.
     */
    public int resetCount;

    /** Writes every field in the fixed order. */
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

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        connected = r.getBool();
        status = orDefault(r.getEnum(STATUS_VALUES), Status.NOT_READY);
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

    private static <E> E orDefault(E v, E d) {
        return v == null ? d : v;
    }
}
