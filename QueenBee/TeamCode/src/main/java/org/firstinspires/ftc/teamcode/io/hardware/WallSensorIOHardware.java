package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;

/**
 * The front REV 2m (CH I2C 2) and the left (CH analog 3), right (EH analog 1), and rear (EH analog 3) lasers. The front
 * sensor never blocks (the driver's {@code getDistance} is never called): in its paced slot one result-ready poll, and
 * only when a measurement is ready one range read in mm. The lasers read volts from the bulk data every loop.
 */
public final class WallSensorIOHardware implements WallSensorIO {
    /** The VL53L0X out-of-range code (8190 or 8191 mm; 65535 from a dead sensor) [VERIFY FL-01]. */
    static final int RANGE_INVALID_MM = 8190;

    /** An unplugged sensor reads as zeros with no error, so this long with no new result counts as unplugged (s). */
    static final double FRONT_SILENT_S = 1.0;

    private final Dev.Range front;
    private final Dev.Analog left;
    private final Dev.Analog right;
    private final Dev.Analog rear;
    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final int frontId;
    /** When the front sensor was first polled with no result since its last one, and its last poll; NaN for none (s). */
    private double quietSinceS = Double.NaN;
    private double lastPollS = Double.NaN;

    WallSensorIOHardware(Dev.Range front, Dev.Analog left, Dev.Analog right, Dev.Analog rear, HardwareLoop loop,
            TxCounter tx, Faults faults) {
        this.front = front;
        this.left = left;
        this.right = right;
        this.rear = rear;
        this.loop = loop;
        this.tx = tx;
        this.faults = faults;
        this.frontId = faults.register("Front REV 2m");
        if (front == null) {
            faults.setConnected(frontId, false);
        }
    }

    @Override
    public void updateInputs(WallSensorInputs in) {
        readFront(in);
        readAnalog(in, WallSensorInputs.LEFT, left, loop.chOk, loop.chSampleNs);
        readAnalog(in, WallSensorInputs.RIGHT, right, loop.ehOk, loop.ehSampleNs);
        readAnalog(in, WallSensorInputs.REAR, rear, loop.ehOk, loop.ehSampleNs);
    }

    private void readFront(WallSensorInputs in) {
        int f = WallSensorInputs.FRONT;
        in.fresh[f] = false;
        in.frontReadNs = 0L;
        if (front == null) {
            in.connected[f] = false;
            return;
        }
        if (!loop.schedule.frontPoll) {
            return;
        }
        long t0 = loop.nowNs();
        try {
            tx.add(TxKind.I2C_STATUS_POLL, frontId);
            boolean ready = front.interruptStatus() != 0;
            if (loop.schedule.allowRangeRead(ready, loop.tS)) {
                tx.add(TxKind.I2C_RANGE_READ, frontId);
                int mm = front.readRangeAndClear();
                in.raw[f] = mm;
                in.timedOut[f] = mm >= RANGE_INVALID_MM;
                in.fresh[f] = true;
                in.sampleNs[f] = loop.nowNs();
            }
            if (ready) {
                quietSinceS = Double.NaN;
            } else if (Double.isNaN(quietSinceS) || loop.tS - lastPollS > FRONT_SILENT_S) {
                quietSinceS = loop.tS;
            }
            boolean first = Double.isNaN(lastPollS);
            lastPollS = loop.tS;
            boolean answers = !(loop.tS - quietSinceS >= FRONT_SILENT_S);
            if (ready || !answers || first) {
                in.connected[f] = answers;
                faults.setConnected(frontId, answers);
            }
        } catch (Throwable t) {
            in.connected[f] = false;
            faults.fault(frontId);
        }
        in.frontReadNs = loop.nowNs() - t0;
    }

    private static void readAnalog(WallSensorInputs in, int face, Dev.Analog a, boolean hubOk, long stampNs) {
        in.fresh[face] = false;
        in.timedOut[face] = false;
        if (a == null || !hubOk) {
            in.connected[face] = false;
            return;
        }
        try {
            in.raw[face] = a.volts();
            in.fresh[face] = true;
            in.connected[face] = true;
            in.sampleNs[face] = stampNs;
        } catch (Throwable t) {
            in.connected[face] = false;
        }
    }

    @Override
    public void applyOutputs(WallSensorOutputs out) {
        loop.frontArmed = out.frontArmed;
        loop.docking = out.docking;
    }
}
