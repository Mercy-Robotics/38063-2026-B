package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * Pinpoint one-shot requests, each sent through {@code SlowWriteQueue}. There is no position write: the start pose lives
 * in the localizer's offset. The settings ride with the write request so replay compares exactly what was asked for.
 */
public final class OdometryOutputs implements LogFields {
    public boolean requestWriteSettings; // write the settings below
    public double settingsXOffsetMm;
    public double settingsYOffsetMm;
    public double settingsTicksPerMm;
    public boolean settingsXReversed;
    public boolean settingsYReversed;
    public double settingsYawScalar = 1.0; // 1.0 = none
    public boolean requestReadback; // read the settings back into OdometryInputs
    public boolean requestCrc; // turn CRC error detection on (refused below firmware 3)
    public boolean requestResetPosAndImu; // the one reset (position to 0 and gyro zero) after the INIT confirm, once still
    public boolean requestRecalibrateImu; // a gyro re-zero only, before START

    @Override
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

    @Override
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

    /** The safe default: nothing moves. */
    public void safe() {
        requestWriteSettings = false;
        requestReadback = false;
        requestCrc = false;
        requestResetPosAndImu = false;
        requestRecalibrateImu = false;
    }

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
}
