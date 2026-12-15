package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.ImuIO;
import org.firstinspires.ftc.teamcode.io.ImuInputs;
import org.firstinspires.ftc.teamcode.io.ImuOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/**
 * The Control Hub IMU (LOCALIZATION.md 5, 6.4, 6.5; AUTO-SPIN.md 6.1): read in its paced slot (loop mod 25 = 2; loop mod 5 = 2
 * while {@code ImuOutputs.fastHeading} is set) or every loop during a burst ({@code I2cSchedule}); each read is two I2C transactions, counted as two: the quaternion (the
 * frozen and identity-quaternion checks of M3 need it; yaw, pitch, and roll are computed from it, so they share its
 * sample) and the yaw rate. Timed into {@code readNs}. Initialization at INIT and every {@code requestReinit} go through
 * the slow-write queue; {@code IMU.initialize} blocks far longer than a slow write [VERIFY FL-01], so a
 * {@code requestReinit} while RUNNING is refused and counted ({@link #reinitRefusals()}). Never throws; a thrown read
 * keeps the last values with {@code connected} false.
 */
public final class ImuIOHardware implements ImuIO, SlowTarget {
    private final Dev.Imu dev;
    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final SlowWriteQueue slow;
    private final int id;
    private final double[] sample = new double[8];
    private boolean lastReinit;
    private long reinitRefusals;

    ImuIOHardware(Dev.Imu dev, HardwareLoop loop, TxCounter tx, Faults faults, SlowWriteQueue slow) {
        this.dev = dev;
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.slow = slow;
        this.id = faults.register("Hub IMU");
        if (dev == null) {
            faults.setConnected(id, false);
        }
    }

    int id() {
        return id;
    }

    /** Queues the INIT initialization (one slow write). */
    void queueSetup() {
        if (dev != null) {
            slow.offer(SlowWriteQueue.Kind.IMU_REINIT, id, 0, 0.0);
        }
    }

    @Override
    public void updateInputs(ImuInputs in) {
        in.fresh = false;
        in.burst = loop.schedule.imuBurst;
        in.readNs = 0L;
        if (dev == null) {
            in.connected = false;
            return;
        }
        if (!loop.schedule.imu && !loop.schedule.imuBurst) {
            return;
        }
        long t0 = loop.nowNs();
        tx.add(TxKind.I2C_READ, id); // the quaternion
        tx.add(TxKind.I2C_READ, id); // the angular velocity
        try {
            dev.read(sample);
            in.yawRad = sample[0];
            in.pitchRad = sample[1];
            in.rollRad = sample[2];
            in.yawRateRadPerS = sample[3];
            in.quatW = sample[4];
            in.quatX = sample[5];
            in.quatY = sample[6];
            in.quatZ = sample[7];
            in.fresh = true;
            in.connected = true;
            faults.setConnected(id, true);
        } catch (Throwable t) {
            in.connected = false;
            faults.fault(id);
        }
        long t1 = loop.nowNs();
        in.readNs = t1 - t0;
        in.sampleNs = t1;
    }

    @Override
    public void applyOutputs(ImuOutputs out) {
        loop.imuBurst = out.burstRequested;
        loop.imuFast = out.fastHeading;
        if (out.requestReinit && !lastReinit) {
            if (loop.phase == MatchInputs.Phase.RUNNING) {
                reinitRefusals++; // IMU.initialize blocks: never while RUNNING
            } else {
                queueSetup();
            }
        }
        lastReinit = out.requestReinit;
    }

    /** {@code requestReinit} edges refused while RUNNING. */
    long reinitRefusals() {
        return reinitRefusals;
    }

    @Override
    public void slowWrite(SlowWriteQueue.Kind kind, int arg, double value) {
        if (dev == null || kind != SlowWriteQueue.Kind.IMU_REINIT) {
            return;
        }
        try {
            if (!dev.initialize()) {
                faults.fault(id);
            }
        } catch (Throwable t) {
            faults.fault(id);
        }
    }
}
