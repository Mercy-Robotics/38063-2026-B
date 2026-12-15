package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;

/**
 * The four wall sensors (TEST-PLAN.md 6.3 wall-ray row): the left (CH analog 3), right and rear (EH analog 1 and 3)
 * goBILDA lasers come free in the bulk data, in volts; the front REV 2m is read the robot's non-blocking way, a status
 * poll in its paced slot and a range read only when a new measurement is ready and at most once per measurement period
 * (ARCHITECTURE.md 5.5), in mm. The ranges come from {@link WallRays}: 25 deg cones of 9 rays in 3 rows against the
 * perimeter and, when a scenario sets them, the {@link FieldBlockers} (balls, robots, the HIVE, FLOWERs) and a
 * clear-panel read-through (M3-PLAN.md 6). Which samples were blocked or read through is truth, kept in
 * {@code WallRays}; the robot sees only the reading.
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
        in.connected[f] = true;
        in.fresh[f] = false;
        in.timedOut[f] = false;
        if (bus.schedule.frontPoll) {
            bus.read(TxKind.I2C_STATUS_POLL, bus.devWallFront);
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
