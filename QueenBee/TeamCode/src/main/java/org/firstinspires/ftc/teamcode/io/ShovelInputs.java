package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** FLOWER shovel feedback, one slot per possible corner-pivot servo. */
public final class ShovelInputs implements LogFields {
    public static final int MAX_CHANNELS = 2;

    public int channels = ShovelIO.CHANNELS; // live channels, 1 or 2
    @KineticInput(units = "V") public final double[] feedbackV = new double[MAX_CHANNELS]; // NaN at or past channels
    public boolean connected;
    public long sampleNs; // EH bulk-read stamp

    @Override
    public void write(LogRecord r) {
        r.putInt(channels);
        r.putDoubles(feedbackV, MAX_CHANNELS);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    @Override
    public void read(LogRecord r) {
        channels = r.getCount(MAX_CHANNELS);
        r.getDoubles(feedbackV, MAX_CHANNELS);
        connected = r.getBool();
        sampleNs = r.getLong();
    }

    /** Feedback of one channel (V), or NaN for a channel the shovel does not have. */
    public double feedback(int channel) {
        return channel >= 0 && channel < channels && channel < MAX_CHANNELS ? feedbackV[channel] : Double.NaN;
    }

    /** Sets every channel past {@link #channels} to NaN (each world calls it after filling). */
    public void maskUnusedChannels() {
        for (int i = Math.max(0, channels); i < MAX_CHANNELS; i++) {
            feedbackV[i] = Double.NaN;
        }
    }
}
