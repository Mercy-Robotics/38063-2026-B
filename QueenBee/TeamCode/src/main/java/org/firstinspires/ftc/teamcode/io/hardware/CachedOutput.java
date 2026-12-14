package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * What {@link CachedMotor}, {@link CachedServo}, and {@link CachedCrServo} share (ARCHITECTURE.md 5.6): one
 * {@link OutputCache} channel on its hub, one {@link Faults} entry (whose id is also the device id in the transaction list
 * and the slow-write queue), and the slow writes that set the device up again after a hub recovery. A missing device
 * (null) is a no-op: nothing is sent, nothing is counted, and it stays disconnected.
 */
abstract class CachedOutput implements SlowTarget {
    final OutputCache cache;
    final Faults faults;
    final SlowWriteQueue slow;
    final int hub;
    final int channel;
    final int id;
    final String name;

    CachedOutput(String name, boolean present, int hub, double threshold, OutputCache cache, Faults faults,
            SlowWriteQueue slow) {
        this.name = name;
        this.cache = cache;
        this.faults = faults;
        this.slow = slow;
        this.hub = hub;
        this.id = faults.register(name);
        this.channel = cache.register(hub, threshold, id);
        if (!present) {
            faults.setConnected(id, false);
        }
    }

    abstract boolean present();

    /** Queues every slow write this device needs at INIT (modes, current alert; nothing for a servo). */
    abstract void queueSetup();

    /** Queues the slow writes after a hub recovery or reset; the INIT setup unless a device says otherwise. */
    void queueRecovery() {
        queueSetup();
    }

    /** Sends {@code value} if the cache says so; a thrown SDK call counts a fault and leaves the channel dirty. */
    final void send(double value) {
        if (!present() || !cache.shouldSend(channel, value)) {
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

    /** The SDK call for one sent value. */
    abstract void call(double value);

    /** Counts one caught SDK exception and marks the device disconnected. */
    final void fault() {
        faults.fault(id);
    }

    /** A loop with no exception on this device: connected again (when present). */
    final void ok() {
        if (present()) {
            faults.setConnected(id, true);
        }
    }

    final boolean connected() {
        return present() && faults.connected(id);
    }

    final long faultCount() {
        return faults.count(id);
    }

    /** The next send goes out whatever its value (a recovery or a reset). */
    final void markDirty() {
        cache.markDirty(channel);
    }

    /** The value last sent (NaN before the first send). */
    final double lastSent() {
        return cache.lastSent(channel);
    }
}
