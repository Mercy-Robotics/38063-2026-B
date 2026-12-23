package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/** One positional servo behind the write cache; positions are clamped to 0 to 1 and a NaN is never sent. */
final class CachedServo extends CachedOutput {
    private final Dev.Servo dev;

    CachedServo(Dev.Servo dev, String name, int hub, boolean reversed, OutputCache cache, Faults faults,
            SlowWriteQueue slow) {
        super(dev, name, hub, reversed, OutputCache.SERVO_THRESHOLD, cache, faults, slow);
        this.dev = dev;
    }

    void setPosition(double position) {
        if (!Double.isNaN(position)) {
            send(Math.max(0.0, Math.min(1.0, position)));
        }
    }

    @Override
    void call(double value) {
        dev.setPosition(value);
    }

    @Override
    void callSlow(SlowWriteQueue.Kind kind, int arg, double value) {
        if (kind == SlowWriteQueue.Kind.SERVO_PWM_ENABLE) {
            dev.setPwmEnabled(arg != 0);
        }
    }
}
