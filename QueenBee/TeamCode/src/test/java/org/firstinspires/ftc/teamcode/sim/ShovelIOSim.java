package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;


/**
 * The FLOWER shovel: one corner-pivot Axon on the EH with feedback volts [VERIFY SHOVEL-v2]. With PWM off it goes
 * limp and no position is sent.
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
