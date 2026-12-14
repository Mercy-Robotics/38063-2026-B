package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.WallSensorIO;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorOutputs;

/**
 * The four wall sensors (LOCALIZATION.md 5, 9; ARCHITECTURE.md 5.5; decision A14 default):
 * <ul>
 *   <li><b>Front REV 2m</b> (CH I2C 2), non-blocking: in its paced slot ({@code I2cSchedule.frontPoll}, only while
 *       {@code frontArmed} was last sent true) one result-ready status poll ({@link TxKind#I2C_STATUS_POLL}); only when it
 *       says a measurement is ready and the schedule allows one per measurement period, one range read with the
 *       interrupt clear ({@link TxKind#I2C_RANGE_READ}). The driver's blocking {@code getDistance} is never called. Raw
 *       value in mm; {@code timedOut} when the sensor reports its out-of-range code ({@link #RANGE_INVALID_MM} or more)
 *       [VERIFY FL-01]. Both calls are timed into {@code frontReadNs} (G13).</li>
 *   <li><b>Left</b> (CH analog 3), <b>right</b> (EH analog 1), <b>rear</b> (EH analog 3) goBILDA lasers: volts from the bulk
 *       data every loop, fresh when that hub's bulk data is good.</li>
 * </ul>
 * Never throws.
 */
public final class WallSensorIOHardware implements WallSensorIO {
    /** The VL53L0X out-of-range code (8190 or 8191 mm; 65535 from a dead sensor) [VERIFY FL-01]. */
    static final int RANGE_INVALID_MM = 8190;

    private final Dev.Range front;
    private final Dev.Analog left;
    private final Dev.Analog right;
    private final Dev.Analog rear;
    private final HardwareLoop loop;
    private final TxCounter tx;
    private final Faults faults;
    private final int frontId;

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
            in.connected[f] = true;
            faults.setConnected(frontId, true);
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
