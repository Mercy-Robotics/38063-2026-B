package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.IndexerIO;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.ball.S1Model;

/**
 * Indexer roller, gate crank, escapement, S2 break-beam, and S1 color sensor. With balls on, S2 and S1 come from
 * the ball path and {@code S1Model}; the over-current alert is read from the plant (not in the EH bulk snapshot).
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
        BallWorld balls = bus.world.balls;
        in.overCurrent = balls != null && eh.ok && bus.world.indexer.overCurrent;
        in.s2Blocked = balls != null ? balls.s2BlockedAt(ch.sampleNs) : ch.s2Blocked;
        in.sampleNs = eh.sampleNs;
        if (bus.s1Enabled) {
            in.s1ReadNs = bus.read(TxKind.I2C_READ, bus.devS1);
            in.s1Fresh = true;
            if (balls != null) {
                S1Model s1 = balls.readS1(in.s1ReadNs);
                in.s1Red = s1.red;
                in.s1Green = s1.green;
                in.s1Blue = s1.blue;
                in.s1Alpha = s1.alpha;
                in.s1DistMm = s1.distMm;
            } else {
                in.s1Red = 0;
                in.s1Green = 0;
                in.s1Blue = 0;
                in.s1Alpha = 0;
                in.s1DistMm = EMPTY_DIST_MM;
            }
        } else {
            in.s1Fresh = false;
        }
    }

    @Override
    public void applyOutputs(IndexerOutputs out) {
        double roller = Math.max(out.rollerPower, -IndexerOutputs.MAX_REVERSE_POWER);
        long at = bus.write(bus.chIndexer, roller);
        if (at >= 0) {
            bus.world.indexer.power.schedule(roller, at);
        }
        long g = bus.write(bus.chGate, out.gatePower);
        if (g >= 0) {
            bus.world.gate.power.schedule(out.gatePower, g);
        }
        if (out.escapementCommanded) {
            long e = bus.write(bus.chEscapement, out.escapementPos);
            if (e >= 0) {
                bus.world.escapement.commanded = true;
                bus.world.escapement.position.schedule(out.escapementPos, e);
            }
        }
        bus.s1Enabled = out.s1Enabled;
    }
}
