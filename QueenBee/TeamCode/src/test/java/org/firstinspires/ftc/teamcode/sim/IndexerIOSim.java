package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;

/**
 * The indexer roller (EH motor), the gate crank (CH CR servo), the S2 break-beam (CH digital, bulk), and the S1 Color
 * V3 (one I2C read every loop only while {@code s1Enabled}; no balls until M5, so it reads an empty chute).
 */
public final class IndexerIOSim implements IndexerIO {
    /** What S1 reports with nothing in front of it [est]. */
    static final double EMPTY_DIST_MM = 200.0;

    private final SimBus bus;

    IndexerIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(IndexerInputs in) {
        SimBus.EhSnapshot eh = bus.eh();
        SimBus.ChSnapshot ch = bus.ch();
        in.connected = eh.ok;
        in.rollerCounts = eh.indexerCounts;
        in.rollerCountsPerS = eh.indexerCountsPerS;
        in.overCurrent = false;
        in.s2Blocked = ch.s2Blocked;
        in.sampleNs = eh.sampleNs;
        if (bus.s1Enabled) {
            in.s1ReadNs = bus.read(TxKind.I2C_READ, bus.devS1);
            in.s1Fresh = true;
            in.s1Red = 0;
            in.s1Green = 0;
            in.s1Blue = 0;
            in.s1Alpha = 0;
            in.s1DistMm = EMPTY_DIST_MM;
        } else {
            in.s1Fresh = false;
        }
    }

    @Override
    public void applyOutputs(IndexerOutputs out) {
        long at = bus.write(bus.chIndexer, out.rollerPower);
        if (at >= 0) {
            bus.world.indexer.power.schedule(out.rollerPower, at);
        }
        long g = bus.write(bus.chGate, out.gatePower);
        if (g >= 0) {
            bus.world.gate.power.schedule(out.gatePower, g);
        }
        bus.s1Enabled = out.s1Enabled;
    }
}
