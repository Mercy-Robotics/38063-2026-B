package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.DriveInputs;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The four drive motors. Power goes through {@code OutputCache}; a zero-power behavior change goes through the
 * {@code SlowWriteQueue}, and the plant switches on the first motor's write.
 */
public final class DriveIOSim implements DriveIO {
    private final SimBus bus;
    private final int[] channels;
    private boolean brakeSent = true;

    DriveIOSim(SimBus bus) {
        this.bus = bus;
        channels = new int[]{bus.chFl, bus.chBl, bus.chFr, bus.chBr};
    }

    @Override
    public void updateInputs(DriveInputs in) {
        in.connected = true;
        in.faultCount = 0;
    }

    @Override
    public void applyOutputs(DriveOutputs out) {
        for (int i = 0; i < DriveOutputs.WHEELS; i++) {
            double p = out.power(i);
            long at = bus.write(channels[i], p);
            if (at >= 0) {
                bus.world.drive.power[i].schedule(p, at);
            }
        }
        if (out.brake != brakeSent) {
            brakeSent = out.brake;
            for (int ch : channels) {
                bus.slow.offer(SlowWriteQueue.Kind.MOTOR_MODE, ch, out.brake ? 1 : 0, 0.0);
            }
        }
    }

    /** A slow write landed (called by {@link SimParts}). */
    void execute(SlowWriteQueue.Kind kind, int device, int arg) {
        if (kind == SlowWriteQueue.Kind.MOTOR_MODE && device == bus.chFl) {
            bus.world.drive.brake.schedule(arg, bus.world.nowNs());
        }
    }
}
