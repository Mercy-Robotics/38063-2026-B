package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;

/**
 * Slow writes (ARCHITECTURE.md 5.6; G3): mode, PIDF, direction, current-alert, servo PWM-enable, and Pinpoint
 * setting writes, each about 4 to 8 ms. At most one per loop, run by {@code Robot} at the end of step 13 through the
 * world's {@link Executor}; each is counted as one {@link TxKind#SLOW_WRITE} and kept as the last write for the log.
 * <b>A stop never waits here</b>: there is no power or position kind; a stop is a plain power-0 write through
 * {@link OutputCache}, sent the same loop. A second offer of the same kind and device replaces the waiting one.
 * Allocation-free.
 */
public final class SlowWriteQueue {
    /** Slow write kinds. No power or position kind exists, on purpose. */
    public enum Kind {
        MOTOR_MODE, PIDF, DIRECTION, CURRENT_ALERT, SERVO_PWM_ENABLE, PINPOINT_SETTINGS, PINPOINT_READBACK,
        PINPOINT_CRC, PINPOINT_RESET_POS_AND_IMU, PINPOINT_RECALIBRATE_IMU, IMU_REINIT
    }

    /** Makes the call (hardware: the SDK call; sim: the plant change; replay: nothing). Must not throw. */
    public interface Executor {
        void execute(Kind kind, int device, int arg, double value);
    }

    public static final int CAPACITY = 32;

    private final TxCounter tx;
    private final Executor executor;
    private final Kind[] kinds = new Kind[CAPACITY];
    private final int[] devices = new int[CAPACITY];
    private final int[] args = new int[CAPACITY];
    private final double[] values = new double[CAPACITY];
    private int head;
    private int size;
    private boolean ranThisLoop;
    private Kind lastKind;
    private int lastDevice = -1;
    private long written;
    private long dropped;
    private long failed;

    public SlowWriteQueue(TxCounter tx, Executor executor) {
        this.tx = tx;
        this.executor = executor;
    }

    /** Queues a write; a waiting write of the same kind and device is replaced. False when full (dropped and counted). */
    public boolean offer(Kind kind, int device, int arg, double value) {
        for (int i = 0; i < size; i++) {
            int j = (head + i) % CAPACITY;
            if (kinds[j] == kind && devices[j] == device) {
                args[j] = arg;
                values[j] = value;
                return true;
            }
        }
        if (size >= CAPACITY) {
            dropped++;
            return false;
        }
        int j = (head + size) % CAPACITY;
        kinds[j] = kind;
        devices[j] = device;
        args[j] = arg;
        values[j] = value;
        size++;
        return true;
    }

    /** Starts a loop: one write may run again. */
    public void beginLoop() {
        ranThisLoop = false;
    }

    /** Runs the oldest waiting write if none ran this loop. True when one ran. */
    public boolean runOne() {
        if (ranThisLoop || size == 0) {
            return false;
        }
        Kind k = kinds[head];
        int d = devices[head];
        int a = args[head];
        double v = values[head];
        kinds[head] = null;
        head = (head + 1) % CAPACITY;
        size--;
        ranThisLoop = true;
        lastKind = k;
        lastDevice = d;
        written++;
        tx.add(TxKind.SLOW_WRITE, d);
        try {
            executor.execute(k, d, a, v);
        } catch (Throwable t) {
            failed++;
        }
        return true;
    }

    /** Drops every waiting write (a new OpMode). */
    public void clear() {
        for (int i = 0; i < CAPACITY; i++) {
            kinds[i] = null;
        }
        head = 0;
        size = 0;
        ranThisLoop = false;
    }

    public int pending() {
        return size;
    }

    public boolean ranThisLoop() {
        return ranThisLoop;
    }

    /** The last write's kind, or null. */
    public Kind lastKind() {
        return lastKind;
    }

    public int lastDevice() {
        return lastDevice;
    }

    public long written() {
        return written;
    }

    public long dropped() {
        return dropped;
    }

    public long failed() {
        return failed;
    }
}
