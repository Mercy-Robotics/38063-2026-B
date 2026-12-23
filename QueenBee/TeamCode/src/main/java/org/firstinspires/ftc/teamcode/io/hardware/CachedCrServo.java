package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/** One continuous-rotation servo behind the write cache; powers are clamped to -1 to 1. */
final class CachedCrServo extends CachedOutput {
    private final Dev.CrServo dev;

    CachedCrServo(Dev.CrServo dev, String name, int hub, boolean reversed, OutputCache cache, Faults faults,
            SlowWriteQueue slow) {
        super(dev, name, hub, reversed, OutputCache.MOTOR_THRESHOLD, cache, faults, slow);
        this.dev = dev;
    }

    /** A NaN or infinite power is sent as an exact 0 and counted as a fault, so the servo never keeps its last power. */
    void setPower(double power) {
        if (Double.isNaN(power) || Double.isInfinite(power)) {
            fault();
            send(0.0);
            return;
        }
        send(Math.max(-1.0, Math.min(1.0, power)));
    }

    @Override
    void call(double value) {
        dev.setPower(value);
    }

    @Override
    void callSlow(SlowWriteQueue.Kind kind, int arg, double value) {
    }
}
