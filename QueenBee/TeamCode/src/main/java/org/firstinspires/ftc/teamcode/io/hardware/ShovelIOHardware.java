package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The FLOWER shovel v2, <b>used at a FLOWER only, never a floor scoop</b>. One servo: channel 0 is EH servo 0 with EH
 * analog 0; channel 1 is not fitted.
 * <p>
 * Limp ([VERIFY SHOVEL-v2]) turns each servo's PWM off once through the {@link SlowWriteQueue} and sends no position. The
 * next commanded position ends it: the position goes out that loop, and a PWM enable replaces a disable still waiting in
 * the queue, so a late disable never cuts a commanded servo. [VERIFY FL-01: a PWM disable skipped while the EH is
 * quarantined leaves the servo holding its last pulse.]
 */
public final class ShovelIOHardware implements ShovelIO {
    private final CachedServo[] servo;
    private final Dev.Analog[] feedback;
    private final int channels;
    private final HardwareLoop loop;
    /** The PWM was turned off (limp) and no position has been sent since. */
    private boolean limp;
    /** The Expansion Hub dropped out: a PWM order queued meanwhile was thrown away. */
    private boolean ehDropped;
    /** A PWM order was given before: a servo never ordered keeps its PWM untouched at a recovery. */
    private boolean pwmOrdered;

    ShovelIOHardware(CachedServo servo0, CachedServo servo1, Dev.Analog feedback0, Dev.Analog feedback1, int channels,
            HardwareLoop loop) {
        this.servo = new CachedServo[] {servo0, servo1};
        this.feedback = new Dev.Analog[] {feedback0, feedback1};
        this.channels = Math.max(1, Math.min(ShovelInputs.MAX_CHANNELS, channels));
        this.loop = loop;
    }

    @Override
    public void updateInputs(ShovelInputs in) {
        in.channels = channels;
        boolean ok = loop.ehOk;
        for (int c = 0; c < channels; c++) {
            ok &= servo[c].present() && feedback[c] != null;
            if (feedback[c] != null && loop.ehOk) {
                try {
                    in.feedbackV[c] = feedback[c].volts();
                } catch (Throwable t) {
                    ok = false;
                }
            }
        }
        in.maskUnusedChannels();
        in.connected = ok;
        in.sampleNs = loop.ehSampleNs;
    }

    @Override
    public void applyOutputs(ShovelOutputs out) {
        if (!loop.ehOk) {
            ehDropped = true;
        } else if (ehDropped) {
            ehDropped = false;
            if (pwmOrdered) {
                offerPwm(!limp);
            }
        }
        if (out.limp()) {
            if (!limp) {
                limp = true;
                offerPwm(false);
            }
            return;
        }
        int n = out.channelsToSend(channels);
        if (n == 0) {
            return; // not commanded: nothing changes (a limp shovel stays limp)
        }
        if (limp) {
            limp = false;
            offerPwm(true);
            for (int c = 0; c < n; c++) {
                servo[c].markDirty();
            }
        }
        for (int c = 0; c < n; c++) {
            servo[c].setPosition(out.positionCmd);
        }
    }

    boolean limp() {
        return limp;
    }

    private void offerPwm(boolean on) {
        pwmOrdered = true;
        for (int c = 0; c < channels; c++) {
            if (servo[c].present()) {
                servo[c].slow.offer(SlowWriteQueue.Kind.SERVO_PWM_ENABLE, servo[c].id, on ? 1 : 0, 0.0);
            }
        }
    }
}
