package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The hub IMU (LOCALIZATION.md 6.4, 6.5): read in its paced slot (every 25th loop) or every loop during a burst
 * (outside the paced rule), two I2C reads each (the quaternion, then the angular velocity), as the hardware counts. {@code fresh} is true only on a loop with a read. Frozen and
 * identity-quaternion faults come from the plant. {@code ImuOutputs.fastHeading} sets {@code SimBus.imuFast}, which the
 * I2C schedule reads for the every-5th-loop slot (M3 G2).
 */
public final class ImuIOSim implements ImuIO {
    private final SimBus bus;

    ImuIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(ImuInputs in) {
        in.connected = true;
        in.burst = bus.schedule.imuBurst;
        if (!bus.schedule.imu && !bus.schedule.imuBurst) {
            in.fresh = false;
            return;
        }
        bus.read(TxKind.I2C_READ, bus.devImu);             // the quaternion (yaw, pitch, roll come from it)
        long at = bus.read(TxKind.I2C_READ, bus.devImu);   // the angular velocity
        ImuPlant p = bus.world.imu;
        in.fresh = true;
        in.yawRad = p.yawRad;
        in.pitchRad = p.pitchRad;
        in.rollRad = p.rollRad;
        in.yawRateRadPerS = p.yawRateRadPerS;
        in.quatW = p.qw;
        in.quatX = p.qx;
        in.quatY = p.qy;
        in.quatZ = p.qz;
        in.sampleNs = at;
        in.readNs = at;
    }

    @Override
    public void applyOutputs(ImuOutputs out) {
        bus.imuBurst = out.burstRequested;
        bus.imuFast = out.fastHeading;
        if (out.requestReinit) {
            bus.slow.offer(SlowWriteQueue.Kind.IMU_REINIT, bus.devImu, 0, 0.0);
        }
    }

    /** A slow write landed (called by {@link SimParts}). */
    void execute(SlowWriteQueue.Kind kind) {
        if (kind == SlowWriteQueue.Kind.IMU_REINIT) {
            bus.world.imu.fault = ImuPlant.Fault.NONE;
        }
    }
}
