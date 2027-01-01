package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;

/**
 * Four wall sensors: left, right, and rear analog lasers come free in bulk data (volts); the front REV 2m is polled
 * in its paced slot (mm). Truth labels stay in {@code WallRays}.
 */
public final class WallSensorIOSim implements WallSensorIO {
    private final SimBus bus;
    private final long[] lastSample = {-1, -1, -1, -1};

    WallSensorIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(WallSensorInputs in) {
        SimBus.ChSnapshot ch = bus.ch();
        SimBus.EhSnapshot eh = bus.eh();
        WallRays w = bus.world.walls;
        analog(in, WallSensorInputs.LEFT, WallRays.LEFT, ch.wallLeftV, true, ch.sampleNs);
        analog(in, WallSensorInputs.RIGHT, WallRays.RIGHT, eh.wallRightV, eh.ok, eh.sampleNs);
        analog(in, WallSensorInputs.REAR, WallRays.REAR, eh.wallRearV, eh.ok, eh.sampleNs);
        int f = WallSensorInputs.FRONT;
        in.fresh[f] = false;
        in.timedOut[f] = false;
        if (bus.schedule.frontPoll) {
            bus.read(TxKind.I2C_STATUS_POLL, bus.devWallFront);
            in.connected[f] = true; // as on the robot: false until the first poll
            boolean ready = w.samples[WallRays.FRONT] != lastSample[f];
            if (bus.schedule.allowRangeRead(ready, bus.world.nowS())) {
                long at = bus.read(TxKind.I2C_RANGE_READ, bus.devWallFront);
                double mm = w.reportedM[WallRays.FRONT] * 1000.0;
                in.raw[f] = Double.isNaN(mm) || mm > WallRays.REV_MAX_MM ? WallRays.REV_OUT_OF_RANGE_MM : mm;
                in.fresh[f] = true;
                in.sampleNs[f] = at;
                in.frontReadNs = at;
                lastSample[f] = w.samples[WallRays.FRONT];
            }
        }
    }

    private void analog(WallSensorInputs in, int face, int ray, double volts, boolean ok, long sampleNs) {
        long s = bus.world.walls.samples[ray];
        in.connected[face] = ok;
        in.raw[face] = volts;
        in.fresh[face] = ok && s != lastSample[face];
        in.timedOut[face] = false;
        in.sampleNs[face] = sampleNs;
        lastSample[face] = s;
    }

    @Override
    public void applyOutputs(WallSensorOutputs out) {
        bus.frontArmed = out.frontArmed;
        bus.docking = out.docking;
    }
}
