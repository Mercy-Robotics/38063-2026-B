package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;

/**
 * The write rules shared by the hardware and sim IOs (ARCHITECTURE.md 5.6; G3), so the sim counts writes exactly as the
 * robot sends them. One cache per world holds every output channel (motor, servo, CR servo, LED):
 * <ul>
 *   <li>skip a value within the channel's threshold of the last sent value (motor 0.005, servo 0.001 [est]);</li>
 *   <li>an exact 0 is always sent the same loop (stops are never late; no write cap, no deferral);</li>
 *   <li>a round-robin keep-alive resends one channel every 5th loop;</li>
 *   <li>a dirty channel (after a hub recovery or a reset) is sent next time, whatever its value;</li>
 *   <li>while the owning hub is quarantined, nothing is sent; each skipped write is counted.</li>
 * </ul>
 * Every sent write is one {@link TxKind#WRITE} in the {@link TxCounter}. Allocation-free after registration.
 */
public final class OutputCache {
    public static final int HUB_CH = 0;
    public static final int HUB_EH = 1;
    /** Motor and CR servo power threshold [est] (home: {@code QbTuning.Io}). */
    public static final double MOTOR_THRESHOLD = QbTuning.Io.MOTOR_THRESHOLD;
    /** Servo position threshold [est] (home: {@code QbTuning.Io}). */
    public static final double SERVO_THRESHOLD = QbTuning.Io.SERVO_THRESHOLD;
    /** One keep-alive resend every this many loops (home: {@code QbTuning.Io}). */
    public static final int KEEP_ALIVE_PERIOD = QbTuning.Io.KEEP_ALIVE_PERIOD;

    private final TxCounter tx;
    private final int[] hub;
    private final int[] device;
    private final double[] threshold;
    private final double[] last;
    private final boolean[] hasLast;
    private final boolean[] dirty;
    private final long[] skipped;
    private final boolean[] quarantined = new boolean[2];
    private int size;
    private int keepAliveNext;
    private int keepAliveChannel = -1;
    private long skippedTotal;

    public OutputCache(TxCounter tx, int capacity) {
        this.tx = tx;
        hub = new int[capacity];
        device = new int[capacity];
        threshold = new double[capacity];
        last = new double[capacity];
        hasLast = new boolean[capacity];
        dirty = new boolean[capacity];
        skipped = new long[capacity];
    }

    /** Registers a channel on a hub; {@code deviceId} is what the {@link TxCounter} list records. Returns the channel. */
    public int register(int hubId, double thresholdValue, int deviceId) {
        if (size >= hub.length) {
            throw new IllegalStateException("OutputCache full (" + hub.length + " channels)");
        }
        hub[size] = hubId;
        threshold[size] = thresholdValue;
        device[size] = deviceId;
        return size++;
    }

    /** Starts a loop: picks this loop's keep-alive channel (every {@link #KEEP_ALIVE_PERIOD}th loop, round robin). */
    public void beginLoop(long loopIndex) {
        keepAliveChannel = -1;
        if (size > 0 && loopIndex % KEEP_ALIVE_PERIOD == 0) {
            keepAliveChannel = keepAliveNext;
            keepAliveNext = (keepAliveNext + 1) % size;
        }
    }

    /**
     * True when {@code value} must be sent on channel {@code ch} this loop; the caller then makes the call. Records the
     * value as sent and counts one write. NaN or infinite is never sent (the drive guard turns it into 0 first).
     */
    public boolean shouldSend(int ch, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return false;
        }
        if (quarantined[hub[ch]]) {
            skipped[ch]++;
            skippedTotal++;
            return false;
        }
        boolean send = dirty[ch]
                || !hasLast[ch]
                || (value == 0.0 && last[ch] != 0.0)
                || Math.abs(value - last[ch]) > threshold[ch]
                || ch == keepAliveChannel;
        if (!send) {
            return false;
        }
        last[ch] = value;
        hasLast[ch] = true;
        dirty[ch] = false;
        tx.add(TxKind.WRITE, device[ch]);
        return true;
    }

    /** The next {@link #shouldSend} of this channel sends, whatever the value. */
    public void markDirty(int ch) {
        dirty[ch] = true;
    }

    /** Every channel of a hub is dirty (after an EH recovery or a CH reset, ARCHITECTURE.md 7.2). */
    public void markHubDirty(int hubId) {
        for (int i = 0; i < size; i++) {
            if (hub[i] == hubId) {
                dirty[i] = true;
            }
        }
    }

    public void setQuarantined(int hubId, boolean on) {
        quarantined[hubId] = on;
    }

    public boolean quarantined(int hubId) {
        return quarantined[hubId];
    }

    public boolean dirty(int ch) {
        return dirty[ch];
    }

    /** The last value sent on a channel (NaN before the first send). */
    public double lastSent(int ch) {
        return hasLast[ch] ? last[ch] : Double.NaN;
    }

    public long skipped(int ch) {
        return skipped[ch];
    }

    public long skippedTotal() {
        return skippedTotal;
    }

    /** This loop's keep-alive channel, or -1. */
    public int keepAliveChannel() {
        return keepAliveChannel;
    }

    public int size() {
        return size;
    }

    public int hubOf(int ch) {
        return hub[ch];
    }
}
