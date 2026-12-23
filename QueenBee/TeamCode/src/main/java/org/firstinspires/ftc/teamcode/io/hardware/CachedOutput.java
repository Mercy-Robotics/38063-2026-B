package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * One output device behind the write cache: a value within the threshold of the last sent one is skipped, an exact 0 is
 * always sent, and nothing is sent while the hub is quarantined. A missing device (null) sends nothing and stays
 * disconnected.
 */
abstract class CachedOutput implements SlowTarget {
    final OutputCache cache;
    final Faults faults;
    final SlowWriteQueue slow;
    final int hub;
    final int channel;
    /** The {@link Faults} id, also the device id in the transaction list and the slow-write queue. */
    final int id;
    private final boolean present;

    CachedOutput(Dev.Reversible dev, String name, int hub, boolean reversed, double threshold, OutputCache cache,
            Faults faults, SlowWriteQueue slow) {
        this.cache = cache;
        this.faults = faults;
        this.slow = slow;
        this.hub = hub;
        this.id = faults.register(name);
        this.channel = cache.register(hub, threshold, id);
        this.present = dev != null;
        if (!present) {
            faults.setConnected(id, false);
            return;
        }
        try {
            dev.setReversed(reversed); // kept by the SDK object: no hub transaction [VERIFY FL-01]
        } catch (Throwable t) {
            fault();
        }
    }

    /** The SDK call for one sent value. */
    abstract void call(double value);

    /** The SDK call for one slow write. */
    abstract void callSlow(SlowWriteQueue.Kind kind, int arg, double value);

    /**
     * Queues the slow writes this device needs at INIT and after a hub recovery. A servo queues none: enabling its PWM
     * with no position drives it to whatever pulse the hub still holds, so it could move in INIT [VERIFY FL-01]. The SDK
     * enables the PWM itself on the first position, and a recovery's dirty mark re-sends the last command.
     */
    void queueSetup() {
    }

    final boolean present() {
        return present;
    }

    /** Sends {@code value} if the cache says so; a thrown SDK call counts a fault and is tried again next loop. */
    final void send(double value) {
        if (!present || !cache.shouldSend(channel, value)) {
            return;
        }
        try {
            call(value);
            faults.setConnected(id, true);
        } catch (Throwable t) {
            fault();
            cache.markDirty(channel);
        }
    }

    @Override
    public final void slowWrite(SlowWriteQueue.Kind kind, int arg, double value) {
        if (!present || cache.quarantined(hub)) {
            return; // a quarantined hub would cost a timeout here; the recovery re-queues the setup writes
        }
        try {
            callSlow(kind, arg, value);
        } catch (Throwable t) {
            fault();
        }
    }

    final void fault() {
        faults.fault(id);
    }

    final boolean connected() {
        return present && faults.connected(id);
    }

    final long faultCount() {
        return faults.count(id);
    }

    /** The next send goes out whatever its value. */
    final void markDirty() {
        cache.markDirty(channel);
    }

    /** The value last sent (NaN before the first send). */
    final double lastSent() {
        return cache.lastSent(channel);
    }
}
