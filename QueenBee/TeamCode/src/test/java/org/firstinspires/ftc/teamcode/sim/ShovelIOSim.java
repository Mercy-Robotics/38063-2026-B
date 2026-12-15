package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;


/**
 * The v2 shovel, FLOWER use only (never takes loose balls; the user's decision of 2026-12-13, M1-PLAN.md 3.3): one
 * corner-pivot Axon on the EH (an options-only second channel reads the same pose with a skew) and its feedback volts
 * from the EH bulk data. {@code commanded = false} sends nothing; one position per loop, sent on change, to every
 * channel. Range and channel count [VERIFY SHOVEL-v2].
 *
 * <p><b>Limp</b> (M5-PLAN.md G19, spec 8.1 and F6, R203): {@code ShovelOutputs.pwmEnabled} false turns the servo's PWM
 * off (the hardware does it through {@code SlowWriteQueue}; here it lands at the write phase), and the plant goes limp
 * until it is true again; while limp no position is sent ({@code out.channelsToSend}, 0 while limp).
 */
public final class ShovelIOSim implements ShovelIO {
    private final SimBus bus;

    ShovelIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(ShovelInputs in) {
        SimBus.EhSnapshot eh = bus.eh();
        in.channels = bus.chShovel.length;
        in.connected = eh.ok;
        in.feedbackV[0] = eh.shovelV[0];
        in.feedbackV[1] = in.channels > 1 ? eh.shovelV[1] : 0.0;
        in.sampleNs = eh.sampleNs;
    }

    @Override
    public void applyOutputs(ShovelOutputs out) {
        ShovelPlant plant = bus.world.shovel;
        boolean pwm = out.pwmEnabled;
        if (pwm != plant.pwmOn && bus.world.hubLink.ehFresh()) {
            plant.pwmOn = pwm;                    // a PWM enable change reaches the hub only while the EH answers
        }
        int n = out.channelsToSend(bus.chShovel.length);
        long first = -1L;
        for (int i = 0; i < n; i++) {
            long at = bus.write(bus.chShovel[i], out.positionCmd);
            if (first < 0) {
                first = at;
            }
        }
        if (first >= 0) {
            plant.commanded = true;
            plant.position.schedule(out.positionCmd, first);
        }
    }
}
