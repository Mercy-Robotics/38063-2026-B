package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;

/**
 * The FLOWER shovel v2 on the robot (ARCHITECTURE.md 6.2, 10.2; M1-PLAN.md 3.3, G10): a full-robot-width shovel on
 * front-corner pivots, <b>used at a FLOWER only, never a floor scoop</b> (the user's decision, 2026-12-13). This class
 * knows no pose at all: it sends the one position command the shovel owner gives and reads the feedback volts back.
 * <ul>
 *   <li>{@code commanded = false} sends nothing ({@link ShovelIO#channelsToSend}); in M1 nobody commands it.</li>
 *   <li>Channels: {@link ShovelIO#CHANNELS} (1, [WAIT SHOVEL-SPEC-v2]). Channel 0 is the reserved v1 port pair
 *       ({@code Ports.SHOVEL}, EH servo 0, and {@code Ports.SHOVEL_FEEDBACK}, EH analog 0). A second corner-pivot servo
 *       gets the same command (a mirrored mount is a servo direction in the generated config, not a different number);
 *       its ports are [WAIT SHOVEL-SPEC-v2], so it is built missing until the spec names them.</li>
 *   <li>Feedback comes from the EH bulk data; channels past {@code channels} read NaN.</li>
 * </ul>
 * Never throws.
 */
public final class ShovelIOHardware implements ShovelIO {
    private final CachedServo[] servo;
    private final Dev.Analog[] feedback;
    private final int channels;
    private final HardwareLoop loop;

    /** Two channels each; a missing or unused one is null (servo inside its {@link CachedServo}). */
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
        int n = ShovelIO.channelsToSend(out, channels);
        for (int c = 0; c < n; c++) {
            servo[c].setPosition(out.positionCmd);
        }
    }
}
