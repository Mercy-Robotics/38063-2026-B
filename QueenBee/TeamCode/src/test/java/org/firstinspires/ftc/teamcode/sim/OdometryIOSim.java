package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OdometryIO;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The goBILDA Pinpoint (LOCALIZATION.md 5, 6.6; AUTO-SPIN.md 6.1 and 8): one I2C read per loop with the status, the
 * pose, the velocities, the pod ticks, and the read time. Every request (settings, read-back, CRC, reset, recalibrate)
 * goes through the {@code SlowWriteQueue}; no position write exists. Device version 3 by default [est until FL-16];
 * {@link SimWorld.Options#pinpointFirmware} sets 1, 2, or 3.
 *
 * <p><b>Failed reads</b> (LOCALIZATION.md 18.2, TEST-PLAN.md 6.7 "scattered bad reads"; M3): with probability
 * {@link SimWorld.Options#pinpointReadFailP}, or while the plant is {@link PinpointPlant#unreachable}, a read returns
 * zero bytes, which the driver turns into: (0, 0, 0) and status 0 (NOT_READY) at firmware 3 without CRC;
 * {@code FAULT_BAD_READ} with the old pose when CRC is on (the CRC8 of zero bytes is not 0); the old pose, silently,
 * at firmware 1 and 2. A link loss or a powered-off device ({@link PinpointPlant#injectLoss}) reads NOT_READY with the
 * frozen values (TEST-PLAN.md 6.7). Each landed reset or recalibrate counts in {@link #resetCount} (M1-REPORT R9).
 */
public final class OdometryIOSim implements OdometryIO {
    static final int DEVICE_VERSION = 3;

    private final SimBus bus;
    private final int firmware;
    private boolean crcOn;
    /** Landed reset and recalibrate writes (the robot's {@code OdometryInputs.resetCount}). */
    int resetCount;
    /** Reads that failed (truth for the tests). */
    long failedReads;
    /** Reads served so far, and the read the next scattered fault lands on (the periodic fault model). */
    private long readIndex;
    private long nextFail;
    // The last values a read delivered (what the driver keeps on a failed read).
    private boolean haveLast;
    private OdometryInputs.Status lastStatus = OdometryInputs.Status.NOT_READY;
    private double lastX;
    private double lastY;
    private double lastH;
    private double lastVx;
    private double lastVy;
    private double lastW;
    private int lastXTicks;
    private int lastYTicks;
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
        firmware = bus.world.options.pinpointFirmware;
    }

    @Override
    public void updateInputs(OdometryInputs in) {
        long at = bus.read(TxKind.I2C_READ, bus.devPinpoint);
        PinpointPlant p = bus.world.pinpoint;
        in.connected = true;
        in.deviceHz = PinpointPlant.DEVICE_HZ;
        in.sampleNs = at;
        in.readNs = at;
        in.deviceVersion = firmware;
        in.crcOn = crcOn;
        in.readbackValid = readbackValid;
        in.readbackXOffsetMm = readbackX;
        in.readbackYOffsetMm = readbackY;
        in.resetCount = resetCount;
        if (p.unreachable()) {
            failedReads++;
            frozen(in, OdometryInputs.Status.NOT_READY);
            return;
        }
        double failP = bus.world.options.pinpointReadFailP;
        int every = bus.world.options.pinpointReadFailEvery;
        boolean periodic = false;
        if (every > 0) {
            if (readIndex == 0) {
                nextFail = bus.world.options.pinpointReadFailPhase;
            }
            if (readIndex == nextFail) {
                periodic = true;
                // the next fault every +/- every/2 reads (mean every): scattered, never bunched
                int half = every / 2;
                nextFail += every - half + (int) Math.floor(bus.world.pinpointReads.uniform() * (2 * half + 1));
            }
            readIndex++;
        }
        if (periodic || (failP > 0.0 && bus.world.pinpointReads.chance(failP))) {
            failedReads++;
            if (firmware >= 3 && crcOn) {
                frozen(in, OdometryInputs.Status.FAULT_BAD_READ);
            } else if (firmware >= 3) {
                in.status = OdometryInputs.Status.NOT_READY;
                in.xMm = 0.0;
                in.yMm = 0.0;
                in.headingRad = 0.0;
                in.vxMmPerS = 0.0;
                in.vyMmPerS = 0.0;
                in.omegaRadPerS = 0.0;
                in.xPodTicks = 0;
                in.yPodTicks = 0;
            } else {
                frozen(in, haveLast ? lastStatus : OdometryInputs.Status.NOT_READY);
            }
            return;
        }
        in.status = status(p.status);
        in.xMm = p.xMm;
        in.yMm = p.yMm;
        in.headingRad = p.headingRad;
        in.vxMmPerS = p.vxMmPerS;
        in.vyMmPerS = p.vyMmPerS;
        in.omegaRadPerS = p.omegaRadPerS;
        in.xPodTicks = (int) p.xTicks;
        in.yPodTicks = (int) p.yTicks;
        haveLast = true;
        lastStatus = in.status;
        lastX = in.xMm;
        lastY = in.yMm;
        lastH = in.headingRad;
        lastVx = in.vxMmPerS;
        lastVy = in.vyMmPerS;
        lastW = in.omegaRadPerS;
        lastXTicks = in.xPodTicks;
        lastYTicks = in.yPodTicks;
    }

    /** The last delivered values with {@code status} (the driver's behavior on a failed or refused read). */
    private void frozen(OdometryInputs in, OdometryInputs.Status status) {
        in.status = status;
        in.xMm = lastX;
        in.yMm = lastY;
        in.headingRad = lastH;
        in.vxMmPerS = lastVx;
        in.vyMmPerS = lastVy;
        in.omegaRadPerS = lastW;
        in.xPodTicks = lastXTicks;
        in.yPodTicks = lastYTicks;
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
                if (p.unreachable()) {
                    readbackValid = false;                   // a failed read returns 0
                    readbackX = 0.0;
                    readbackY = 0.0;
                    break;
                }
                readbackValid = !p.settingsLost;
                readbackX = p.xOffsetMm;
                readbackY = p.yOffsetMm;
                break;
            case PINPOINT_CRC:
                crcOn = firmware >= 3 && !bus.world.options.pinpointCrcIgnored;
                break;
            case PINPOINT_RESET_POS_AND_IMU:
                p.requestReset();
                resetCount++;
                break;
            case PINPOINT_RECALIBRATE_IMU:
                p.requestRecalibrate();
                resetCount++;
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
