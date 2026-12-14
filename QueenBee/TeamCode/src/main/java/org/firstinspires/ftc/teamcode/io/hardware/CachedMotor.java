package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * One DC motor behind the write cache (ARCHITECTURE.md 5.6; TEST-PLAN.md 4.5 {@code CachedMotorTest}): a power within
 * {@link OutputCache#MOTOR_THRESHOLD} of the last sent value is skipped; an exact 0 is sent the same loop; the cache's
 * round-robin keep-alive resends; while the motor's hub is quarantined nothing is sent and each skip is counted.
 * <p>
 * The direction is set once at build time (the SDK keeps it on the motor object and negates power and position itself,
 * so it costs no hub transaction [VERIFY FL-01]). The zero-power behavior, the run mode, and the current alert are hub
 * commands, so they go through the {@link SlowWriteQueue} (one per loop), at INIT and again after a hub recovery. Reads
 * come from the MANUAL bulk cache; the IO that reads catches any exception and calls {@link #fault()}.
 */
final class CachedMotor extends CachedOutput {
    /** {@code MOTOR_MODE} argument bits. */
    static final int MODE_BRAKE = 1;
    static final int MODE_RUN_WITHOUT_ENCODER = 2;

    private final Dev.Motor dev;
    private final double currentAlertA;
    private boolean brake;
    private boolean runModePending;

    /**
     * @param reversed the configured direction (from {@code QbConfig.Directions})
     * @param currentAlertA the over-current alert level (A) written at INIT, NaN for none
     */
    CachedMotor(Dev.Motor dev, String name, int hub, boolean reversed, boolean brake, double currentAlertA,
            OutputCache cache, Faults faults, SlowWriteQueue slow) {
        super(name, dev != null, hub, OutputCache.MOTOR_THRESHOLD, cache, faults, slow);
        this.dev = dev;
        this.brake = brake;
        this.currentAlertA = currentAlertA;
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

    /** The device, for reads (null when missing). */
    Dev.Motor dev() {
        return dev;
    }

    /** Sends a power; a NaN or infinite power is sent as an exact 0 and counted as a fault (AUTO-SPIN C5). */
    void setPower(double power) {
        if (Double.isNaN(power) || Double.isInfinite(power)) {
            fault();
            send(0.0);
            return;
        }
        send(power);
    }

    @Override
    void call(double value) {
        dev.setPower(value);
    }

    /** A brake-mode change is a slow write, queued only when the mode changes. */
    void setBrake(boolean on) {
        if (on != brake) {
            brake = on;
            offerMode();
        }
    }

    boolean brake() {
        return brake;
    }

    @Override
    void queueSetup() {
        if (dev == null) {
            return;
        }
        runModePending = true;
        offerMode();
        if (!Double.isNaN(currentAlertA)) {
            slow.offer(SlowWriteQueue.Kind.CURRENT_ALERT, id, 0, currentAlertA);
        }
    }

    private void offerMode() {
        if (dev == null) {
            return;
        }
        int arg = (brake ? MODE_BRAKE : 0) | (runModePending ? MODE_RUN_WITHOUT_ENCODER : 0);
        slow.offer(SlowWriteQueue.Kind.MOTOR_MODE, id, arg, 0.0);
    }

    @Override
    public void slowWrite(SlowWriteQueue.Kind kind, int arg, double value) {
        if (dev == null || cache.quarantined(hub)) {
            return; // a quarantined hub would cost a timeout here; the recovery re-queues the setup writes
        }
        try {
            switch (kind) {
                case MOTOR_MODE:
                    if ((arg & MODE_RUN_WITHOUT_ENCODER) != 0) {
                        dev.setRunWithoutEncoder();
                        runModePending = false;
                    }
                    dev.setBrake((arg & MODE_BRAKE) != 0);
                    break;
                case DIRECTION:
                    dev.setReversed(arg != 0);
                    break;
                case CURRENT_ALERT:
                    dev.setCurrentAlertAmps(value);
                    break;
                default:
                    break;
            }
        } catch (Throwable t) {
            fault();
        }
    }
}
