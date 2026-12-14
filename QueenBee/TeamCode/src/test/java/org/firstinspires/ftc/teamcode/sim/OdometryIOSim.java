package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The goBILDA Pinpoint (LOCALIZATION.md 5, 6.6; AUTO-SPIN.md 6.1 and 8): one I2C read per loop with the status, the
 * pose, the velocities, the pod ticks, and the read time. Every request (settings, read-back, CRC, reset, recalibrate)
 * goes through the {@code SlowWriteQueue}; no position write exists. Device version 3 [est until FL-16].
 */
public final class OdometryIOSim implements OdometryIO {
    static final int DEVICE_VERSION = 3;

    private final SimBus bus;
    private boolean crcOn;
    private boolean readbackValid;
    private double readbackX;
    private double readbackY;
    private double setX;
    private double setY;
    private double setTicks;
    private double setDirX = 1.0;
    private double setDirY = 1.0;
    private double setYaw = 1.0;

    OdometryIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(OdometryInputs in) {
        long at = bus.read(TxKind.I2C_READ, bus.devPinpoint);
        PinpointPlant p = bus.world.pinpoint;
        in.connected = true;
        in.status = status(p.status);
        in.deviceHz = PinpointPlant.DEVICE_HZ;
        in.xMm = p.xMm;
        in.yMm = p.yMm;
        in.headingRad = p.headingRad;
        in.vxMmPerS = p.vxMmPerS;
        in.vyMmPerS = p.vyMmPerS;
        in.omegaRadPerS = p.omegaRadPerS;
        in.sampleNs = at;
        in.readNs = at;
        in.xPodTicks = (int) p.xTicks;
        in.yPodTicks = (int) p.yTicks;
        in.deviceVersion = DEVICE_VERSION;
        in.crcOn = crcOn;
        in.readbackValid = readbackValid;
        in.readbackXOffsetMm = readbackX;
        in.readbackYOffsetMm = readbackY;
    }

    @Override
    public void applyOutputs(OdometryOutputs out) {
        if (out.requestWriteSettings) {
            setX = out.settingsXOffsetMm;
            setY = out.settingsYOffsetMm;
            setTicks = out.settingsTicksPerMm;
            setDirX = out.settingsXReversed ? -1.0 : 1.0;
            setDirY = out.settingsYReversed ? -1.0 : 1.0;
            setYaw = out.settingsYawScalar;
            bus.slow.offer(SlowWriteQueue.Kind.PINPOINT_SETTINGS, bus.devPinpoint, 0, 0.0);
        }
        if (out.requestReadback) {
            bus.slow.offer(SlowWriteQueue.Kind.PINPOINT_READBACK, bus.devPinpoint, 0, 0.0);
        }
        if (out.requestCrc) {
            bus.slow.offer(SlowWriteQueue.Kind.PINPOINT_CRC, bus.devPinpoint, 0, 0.0);
        }
        if (out.requestResetPosAndImu) {
            bus.slow.offer(SlowWriteQueue.Kind.PINPOINT_RESET_POS_AND_IMU, bus.devPinpoint, 0, 0.0);
        }
        if (out.requestRecalibrateImu) {
            bus.slow.offer(SlowWriteQueue.Kind.PINPOINT_RECALIBRATE_IMU, bus.devPinpoint, 0, 0.0);
        }
    }

    /** A slow write landed (called by {@link SimParts}). */
    void execute(SlowWriteQueue.Kind kind) {
        PinpointPlant p = bus.world.pinpoint;
        switch (kind) {
            case PINPOINT_SETTINGS:
                p.applySettings(setX, setY, setTicks > 0.0 ? setTicks : PinpointPlant.COUNTS_PER_MM, setDirX, setDirY,
                        setYaw);
                break;
            case PINPOINT_READBACK:
                readbackValid = !p.settingsLost;
                readbackX = p.xOffsetMm;
                readbackY = p.yOffsetMm;
                break;
            case PINPOINT_CRC:
                crcOn = DEVICE_VERSION >= 3;
                break;
            case PINPOINT_RESET_POS_AND_IMU:
                p.requestReset();
                break;
            case PINPOINT_RECALIBRATE_IMU:
                p.requestRecalibrate();
                break;
            default:
                break;
        }
    }

    private static OdometryInputs.Status status(PinpointPlant.Status s) {
        switch (s) {
            case READY:
                return OdometryInputs.Status.READY;
            case CALIBRATING:
                return OdometryInputs.Status.CALIBRATING;
            case FAULT_BAD_READ:
                return OdometryInputs.Status.FAULT_BAD_READ;
            default:
                return OdometryInputs.Status.NOT_READY;
        }
    }
}
