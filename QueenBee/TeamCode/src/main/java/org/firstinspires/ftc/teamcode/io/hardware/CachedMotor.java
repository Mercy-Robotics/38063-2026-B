package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * One DC motor behind the write cache. The zero-power behavior, the run mode, and the current alert are hub commands, so
 * they go through the {@link SlowWriteQueue}.
 */
final class CachedMotor extends CachedOutput {
    /** {@code MOTOR_MODE} argument bits. */
    static final int MODE_BRAKE = 1;
    static final int MODE_RUN_WITHOUT_ENCODER = 2;

    private final Dev.Motor dev;
    private final double currentAlertA;
    private boolean brake;
    private boolean runModePending;

    /** {@code currentAlertA}: the over-current alert level (A) written at INIT, NaN for none. */
    CachedMotor(Dev.Motor dev, String name, int hub, boolean reversed, boolean brake, double currentAlertA,
            OutputCache cache, Faults faults, SlowWriteQueue slow) {
        super(dev, name, hub, reversed, OutputCache.MOTOR_THRESHOLD, cache, faults, slow);
        this.dev = dev;
        this.brake = brake;
        this.currentAlertA = currentAlertA;
    }

    /** The device, for reads (null when missing). */
    Dev.Motor dev() {
        return dev;
    }

    /** A NaN or infinite power is sent as an exact 0 and counted as a fault, so the motor never keeps its last power. */
    void setPower(double power) {
        if (Double.isNaN(power) || Double.isInfinite(power)) {
            fault();
            send(0.0);
            return;
        }
        send(power);
    }

    /** An exact 0 past the cache, for a hub that may be lost: not recorded as sent. */
    void stopNow() {
        try {
            dev.setPower(0.0);
        } catch (Throwable t) {
            fault();
        }
    }

    @Override
    void call(double value) {
        dev.setPower(value);
    }

    /** A slow write, queued only when the mode changes. */
    void setBrake(boolean on) {
        if (on != brake) {
            brake = on;
            offerMode();
        }
    }

    @Override
    void queueSetup() {
        if (!present()) {
            return;
        }
        runModePending = true;
        offerMode();
        if (!Double.isNaN(currentAlertA)) {
            slow.offer(SlowWriteQueue.Kind.CURRENT_ALERT, id, 0, currentAlertA);
        }
    }

    private void offerMode() {
        if (present()) {
            int arg = (brake ? MODE_BRAKE : 0) | (runModePending ? MODE_RUN_WITHOUT_ENCODER : 0);
            slow.offer(SlowWriteQueue.Kind.MOTOR_MODE, id, arg, 0.0);
        }
    }

    @Override
    void callSlow(SlowWriteQueue.Kind kind, int arg, double value) {
        if (kind == SlowWriteQueue.Kind.MOTOR_MODE) {
            if ((arg & MODE_RUN_WITHOUT_ENCODER) != 0) {
                dev.setRunWithoutEncoder();
                runModePending = false;
            }
            dev.setBrake((arg & MODE_BRAKE) != 0);
        } else if (kind == SlowWriteQueue.Kind.CURRENT_ALERT) {
            dev.setCurrentAlertAmps(value);
        }
    }
}
