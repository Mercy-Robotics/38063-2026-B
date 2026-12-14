package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;

/**
 * The turret: the Through Bore count from the CH bulk data (through {@code frontLeft}'s encoder port), and one power
 * written to both CR servos (2 writes, decision A4 default).
 */
public final class TurretIOSim implements TurretIO {
    private final SimBus bus;

    TurretIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(TurretInputs in) {
        SimBus.ChSnapshot ch = bus.ch();
        in.connected = true;
        in.rawCounts = ch.turretCounts;
        in.rawCountsPerS = ch.turretCountsPerS;
        in.sampleNs = ch.sampleNs;
    }

    @Override
    public void applyOutputs(TurretOutputs out) {
        long a = bus.write(bus.chTurretA, out.power);
        long b = bus.write(bus.chTurretB, out.power);
        long at = a >= 0 ? a : b;
        if (at >= 0) {
            bus.world.turret.power.schedule(out.power, at);
        }
    }
}
