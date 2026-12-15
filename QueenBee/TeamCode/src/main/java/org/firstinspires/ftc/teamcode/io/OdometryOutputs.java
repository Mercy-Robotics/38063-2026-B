package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Pinpoint one-shot requests (LOCALIZATION.md 6.1, 6.6.1, 6.6.2; AUTO-SPIN.md 6.1): each is sent through
 * {@code SlowWriteQueue}, one per loop. **There is no position write** ("reset once, never write"): the start pose lives
 * in the localizer's offset. M1 code issues no request at all; {@code GyroGuard} and {@code PinpointSetup} (M3) do (G8).
 * The settings values ride with the write request so replay compares exactly what was asked for.
 */
public final class OdometryOutputs {
    /** Write the settings below (offsets, resolution, directions, yaw scalar). */
    public boolean requestWriteSettings;
    /** Pod x offset to write (mm), from QbConfig. */
    public double settingsXOffsetMm;
    /** Pod y offset to write (mm), from QbConfig. */
    public double settingsYOffsetMm;
    /** Pod resolution to write (ticks/mm). */
    public double settingsTicksPerMm;
    /** Reverse the x pod. */
    public boolean settingsXReversed;
    /** Reverse the y pod. */
    public boolean settingsYReversed;
    /** Yaw scalar to write (1.0 = none). */
    public double settingsYawScalar = 1.0;
    /** Read the settings back (filled into OdometryInputs). */
    public boolean requestReadback;
    /** Turn CRC error detection on (the hardware refuses below firmware 3). */
    public boolean requestCrc;
    /** The one reset (position to 0 and gyro zero) after the INIT confirm, once still (GyroGuard, M3). */
    public boolean requestResetPosAndImu;
    /** A gyro re-zero only (no position change) before START (GyroGuard, M3). */
    public boolean requestRecalibrateImu;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(requestWriteSettings);
        r.putDouble(settingsXOffsetMm);
        r.putDouble(settingsYOffsetMm);
        r.putDouble(settingsTicksPerMm);
        r.putBool(settingsXReversed);
        r.putBool(settingsYReversed);
        r.putDouble(settingsYawScalar);
        r.putBool(requestReadback);
        r.putBool(requestCrc);
        r.putBool(requestResetPosAndImu);
        r.putBool(requestRecalibrateImu);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        requestWriteSettings = r.getBool();
        settingsXOffsetMm = r.getDouble();
        settingsYOffsetMm = r.getDouble();
        settingsTicksPerMm = r.getDouble();
        settingsXReversed = r.getBool();
        settingsYReversed = r.getBool();
        settingsYawScalar = r.getDouble();
        requestReadback = r.getBool();
        requestCrc = r.getBool();
        requestResetPosAndImu = r.getBool();
        requestRecalibrateImu = r.getBool();
    }

    /**
     * Copies every field from {@code o} (step 9 puts step 5's requests back after the safe defaults; the guards stay the
     * only owners that raise a flag).
     */
    public void copyFrom(OdometryOutputs o) {
        requestWriteSettings = o.requestWriteSettings;
        settingsXOffsetMm = o.settingsXOffsetMm;
        settingsYOffsetMm = o.settingsYOffsetMm;
        settingsTicksPerMm = o.settingsTicksPerMm;
        settingsXReversed = o.settingsXReversed;
        settingsYReversed = o.settingsYReversed;
        settingsYawScalar = o.settingsYawScalar;
        requestReadback = o.requestReadback;
        requestCrc = o.requestCrc;
        requestResetPosAndImu = o.requestResetPosAndImu;
        requestRecalibrateImu = o.requestRecalibrateImu;
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        requestWriteSettings = false;
        requestReadback = false;
        requestCrc = false;
        requestResetPosAndImu = false;
        requestRecalibrateImu = false;
    }
}
