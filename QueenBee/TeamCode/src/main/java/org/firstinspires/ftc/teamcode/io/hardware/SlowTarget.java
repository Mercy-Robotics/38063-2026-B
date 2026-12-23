package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/** Takes the slow writes registered under its device id. Must not throw. */
interface SlowTarget {
    void slowWrite(SlowWriteQueue.Kind kind, int arg, double value);
}
