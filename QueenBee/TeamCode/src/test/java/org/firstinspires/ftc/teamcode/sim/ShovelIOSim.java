package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.ShovelIO;
import org.firstinspires.ftc.teamcode.io.ShovelInputs;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;

/**
 * The v2 shovel, FLOWER use only (never a pickup of loose balls; the user's decision of 2026-12-13, M1-PLAN.md 3.3):
 * one or two corner-pivot servos on the EH and their feedback volts from the EH bulk data. {@code commanded = false}
 * sends nothing; one position per loop, sent on change, to every channel. Range and channel count
 * [WAIT SHOVEL-SPEC-v2].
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
        int n = ShovelIO.channelsToSend(out, bus.chShovel.length);
        long first = -1L;
        for (int i = 0; i < n; i++) {
            long at = bus.write(bus.chShovel[i], out.positionCmd);
            if (first < 0) {
                first = at;
            }
        }
        if (first >= 0) {
            bus.world.shovel.pivot.commanded = true;
            bus.world.shovel.pivot.position.schedule(out.positionCmd, first);
        }
    }
}
