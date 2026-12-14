package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * One continuous-rotation servo behind the write cache (ARCHITECTURE.md 5.6; {@code CachedCrServoTest}): the rules of
 * {@link CachedMotor} for a power (threshold {@link OutputCache#MOTOR_THRESHOLD}, an exact 0 sent the same loop); no PWM
 * enable is ever queued ({@link #queueSetup}). Powers are clamped to -1 to 1; a NaN or infinite power is sent as an exact
 * 0 and counted as a fault (a kept last power is AUTO-SPIN C5).
 */
final class CachedCrServo extends CachedOutput {
    private final Dev.CrServo dev;

    CachedCrServo(Dev.CrServo dev, String name, int hub, boolean reversed, OutputCache cache, Faults faults,
            SlowWriteQueue slow) {
        super(name, dev != null, hub, OutputCache.MOTOR_THRESHOLD, cache, faults, slow);
        this.dev = dev;
        if (dev != null) {
            try {
                dev.setReversed(reversed);
            } catch (Throwable t) {
                fault();
            }
        }
    }

    @Override
    boolean present() {
        return dev != null;
    }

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

    /**
     * No setup write, at INIT or after a hub recovery: an explicit PWM enable with no power drives the servo to whatever
     * pulse the hub still holds (the last OpMode's, or the power-on default after a hub reset), so a servo could move in
     * INIT or while uncommanded (ARCHITECTURE.md 5.1) [VERIFY on a hub, FL-01]. The SDK enables the PWM itself on a
     * {@code setPower} (its {@code internalSetPulseWidth}), which the START stagger places on RUNNING loop 2; after a
     * recovery the dirty mark re-sends the last commanded power, and an uncommanded servo stays off. (The SDK skips a
     * repeated value and a repeated enable alike, so an explicit enable would not help a recovery either [VERIFY FL-01:
     * an EH reset recovery re-enables a commanded servo].)
     */
    @Override
    void queueSetup() {
    }

    @Override
    void queueRecovery() {
    }

    @Override
    public void slowWrite(SlowWriteQueue.Kind kind, int arg, double value) {
        if (dev == null || cache.quarantined(hub)) {
            return; // a quarantined hub would cost a timeout here; the recovery re-queues the setup writes
        }
        try {
            if (kind == SlowWriteQueue.Kind.SERVO_PWM_ENABLE) {
                dev.setPwmEnabled(arg != 0);
            } else if (kind == SlowWriteQueue.Kind.DIRECTION) {
                dev.setReversed(arg != 0);
            }
        } catch (Throwable t) {
            fault();
        }
    }
}
