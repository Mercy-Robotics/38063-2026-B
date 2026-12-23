package org.firstinspires.ftc.teamcode.io;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;

/**
 * Slow writes (modes, current alerts, servo PWM enable, Pinpoint settings: about 4 to 8 ms each), at most one per loop.
 * A stop never waits here: there is no power or position kind, on purpose; a stop goes through {@link OutputCache} the
 * same loop.
 */
public final class SlowWriteQueue {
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

    public SlowWriteQueue(TxCounter tx, Executor executor) {
        this.tx = tx;
        this.executor = executor;
    }

    /** Queues a write; a waiting write of the same kind and device is replaced. False when full. */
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
            // counted by the target; a slow write never breaks the loop
        }
        return true;
    }

    public void clear() {
        Arrays.fill(kinds, null);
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
}
