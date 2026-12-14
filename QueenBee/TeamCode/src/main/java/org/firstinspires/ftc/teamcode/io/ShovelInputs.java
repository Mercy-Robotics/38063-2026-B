package org.firstinspires.ftc.teamcode.io;

import com.kinetic.KineticInput;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * FLOWER shovel v2 feedback (ARCHITECTURE.md 6.2, 10.2; M1-PLAN.md 3.3): one or two channels (the front-corner pivots),
 * feedback volts per channel. FLOWER only, never a floor scoop. The channel count, the feedback-to-pose map, the pose
 * range, and the stop band are [WAIT SHOVEL-SPEC-v2].
 */
public final class ShovelInputs {
    /** Fixed channel slots (front-left and front-right corner pivots). */
    public static final int MAX_CHANNELS = 2;

    /** Live channels, 1 or 2 ({@link ShovelIO#CHANNELS} [WAIT SHOVEL-SPEC-v2]). */
    public int channels = ShovelIO.CHANNELS;
    /** Feedback volts per channel; a channel at or past {@link #channels} is NaN. */
    @KineticInput(units = "V") public final double[] feedbackV = new double[2];
    /** The feedback read succeeded. */
    public boolean connected;
    /** Bulk-read stamp of the hub carrying the feedback (ns). */
    public long sampleNs;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putInt(channels);
        r.putDoubles(feedbackV, 2);
        r.putBool(connected);
        r.putLong(sampleNs);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        channels = r.getCount(MAX_CHANNELS);
        r.getDoubles(feedbackV, 2);
        connected = r.getBool();
        sampleNs = r.getLong();
    }

    /** Feedback of one channel, or NaN for a channel the shovel does not have (a second channel when {@code channels} is 1). */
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
