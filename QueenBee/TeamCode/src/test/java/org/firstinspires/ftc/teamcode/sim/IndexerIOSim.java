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
    private final java.util.SplittableRandom empty = new java.util.SplittableRandom(1L);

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
        if (bus.s1Enabled && bus.world.s1Fault == SimWorld.S1Fault.THROWS) {
            in.s1ReadNs = bus.read(TxKind.I2C_READ, bus.devS1);
            in.s1Fresh = false;
            in.connected = false;
        } else if (bus.s1Enabled && bus.world.s1Fault == SimWorld.S1Fault.ZEROS) {
            // what the hardware class reports for the SDK's zeros: no distance, the colors it had
            in.s1ReadNs = bus.read(TxKind.I2C_READ, bus.devS1);
            in.s1Fresh = true;
            in.s1DistMm = Double.NaN;
        } else if (bus.s1Enabled) {
            // the hardware class's transactions: the status, the color data when new, the proximity
            long at = bus.read(TxKind.I2C_READ, bus.devS1);
            S1Model s1 = balls != null ? balls.readS1(at) : null;
            if (s1 == null || s1.newColors) {
                bus.read(TxKind.I2C_READ, bus.devS1);
            }
            in.s1ReadNs = bus.read(TxKind.I2C_READ, bus.devS1);
            in.s1Fresh = true;
            if (s1 != null) {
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
                in.s1DistMm = S1Model.emptyMm(empty);
            }
        } else {
            in.s1Fresh = false;
        }
    }

    @Override
    public void applyOutputs(IndexerOutputs out) {
        double roller = out.limited(out.rollerPower);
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
