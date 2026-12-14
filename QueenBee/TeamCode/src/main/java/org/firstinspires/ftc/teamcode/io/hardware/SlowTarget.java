package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * A device that takes slow writes (ARCHITECTURE.md 5.6): {@link HardwareParts}' {@link SlowWriteQueue.Executor} hands each
 * write to the target registered under its device id. Must not throw (the target catches and counts SDK exceptions).
 */
interface SlowTarget {
    void slowWrite(SlowWriteQueue.Kind kind, int arg, double value);
}
