package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LiftOutputs;

/** The lift motor (EH, bulk data); the plant has hard stops at 0 and 150 mm. */
public final class LiftIOSim implements LiftIO {
    private final SimBus bus;

    LiftIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(LiftInputs in) {
        SimBus.EhSnapshot eh = bus.eh();
        in.connected = eh.ok;
        in.rawCounts = eh.liftCounts;
        in.rawCountsPerS = eh.liftCountsPerS;
        in.overCurrent = eh.liftOverCurrent;
        in.sampleNs = eh.sampleNs;
    }

    @Override
    public void applyOutputs(LiftOutputs out) {
        long at = bus.write(bus.chLift, out.power);
        if (at >= 0) {
            bus.world.lift.power.schedule(out.power, at);
        }
    }
}
