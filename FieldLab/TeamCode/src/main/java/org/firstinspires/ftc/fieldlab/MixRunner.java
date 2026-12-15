package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.I2cDeviceSynch;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.shared.bench.MixOp;
import org.firstinspires.ftc.shared.bench.TxMix;

/**
 * Runs one loop of an FL-02 synthetic mix ({@link TxMix}) on the StarterBot's hubs: each {@link MixOp} becomes the
 * matching hardware call. CH motor writes go round the four drive motors (on blocks, through the guard's clamp,
 * alternating 0.05 and 0.06 so no layer skips a write); EH motor, servo, and CR servo writes go to the spare ports
 * (G15). In spares-only mode (FL-02 First Two Seconds, a Read card) the CH motor writes go to the CH spare CR servo
 * instead, so nothing moves. A missing device skips its op and is named by {@link #missing()}. Allocation-free per loop
 * except what the SDK calls allocate.
 */
final class MixRunner {
    static final int RANGE_STATUS_REG = 0x13;

    private final Devices dev;
    private final FieldLabGuard guard;
    private final boolean sparesOnly;
    private final MixOp[] ops = new MixOp[TxMix.MAX_OPS];
    private final DcMotorEx[] drive;
    private final I2cDeviceSynch range;
    private long chWrites;
    private long ehWrites;
    private long servoWrites;
    private long crWrites;
    private long imuReads;
    private long skipped;

    MixRunner(Devices dev, FieldLabGuard guard, boolean sparesOnly) {
        this.dev = dev;
        this.guard = guard;
        this.sparesOnly = sparesOnly;
        this.drive = dev.drive();
        I2cDeviceSynch c = null;
        if (dev.rev2m != null) {
            try {
                c = dev.rev2m.getDeviceClient();
            } catch (Exception e) {
                c = null;
            }
        }
        this.range = c;
    }

    /** Runs loop {@code loop} of {@code mix}; returns the ops run. */
    int run(TxMix mix, long loop) {
        int n = mix.ops(loop, ops);
        for (int k = 0; k < n; k++) {
            try {
                if (!op(ops[k])) {
                    skipped++;
                }
            } catch (Exception e) {
                skipped++;
            }
        }
        return n;
    }

    private boolean op(MixOp op) {
        switch (op) {
            case BULK_CH:
                return bulk(dev.ch);
            case BULK_EH:
                return bulk(dev.eh);
            case I2C_PINPOINT:
                if (dev.pinpoint == null) {
                    return false;
                }
                dev.pinpoint.update();
                return true;
            case I2C_IMU:
                if (dev.imu == null) {
                    return false;
                }
                if ((imuReads++ & 1) == 0) {
                    dev.imu.getRobotYawPitchRollAngles();
                } else {
                    dev.imu.getRobotAngularVelocity(AngleUnit.RADIANS);
                }
                return true;
            case I2C_COLOR_V3:
                if (dev.color == null) {
                    return false;
                }
                dev.color.getNormalizedColors();
                return true;
            case I2C_REV2M_STATUS:
                if (range == null) {
                    return false;
                }
                range.read8(RANGE_STATUS_REG);
                return true;
            case BATTERY_READ:
                if (dev.ch == null) {
                    return false;
                }
                dev.ch.getInputVoltage(VoltageUnit.VOLTS);
                return true;
            case WRITE_MOTOR_CH:
                if (sparesOnly) {
                    return crWrite();
                }
                DcMotorEx m = drive[(int) (chWrites & 3)];
                double p = ((chWrites >> 2) & 1) == 0 ? 0.05 : 0.06;
                chWrites++;
                if (m == null) {
                    return false;
                }
                m.setPower(guard.clamp(p));
                return true;
            case WRITE_MOTOR_EH:
                if (dev.motorEhSpare == null) {
                    return false;
                }
                dev.motorEhSpare.setPower(guard.clamp((ehWrites++ & 1) == 0 ? 0.05 : 0.06));
                return true;
            case WRITE_SERVO:
                if (dev.servoSpare == null) {
                    return false;
                }
                dev.servoSpare.setPosition((servoWrites++ & 1) == 0 ? 0.50 : 0.51);
                return true;
            case WRITE_CR_SERVO:
                return crWrite();
            default:
                return false;
        }
    }

    private boolean crWrite() {
        if (dev.crServoSpare == null) {
            return false;
        }
        dev.crServoSpare.setPower(guard.clamp((crWrites++ & 1) == 0 ? 0.05 : 0.06));
        return true;
    }

    private static boolean bulk(LynxModule m) {
        if (m == null) {
            return false;
        }
        m.clearBulkCache();
        m.getBulkData();
        return true;
    }

    /** Ops skipped (a missing device or a failed call). */
    long skipped() {
        return skipped;
    }

    /** The devices the mixes need that are missing, for the file header ("" when none). */
    String missing() {
        StringBuilder b = new StringBuilder();
        append(b, dev.ch == null, "controlHub");
        append(b, dev.eh == null, "expansionHub");
        append(b, dev.pinpoint == null, Devices.PINPOINT);
        append(b, dev.imu == null, Devices.IMU_NAME);
        append(b, dev.color == null, Devices.COLOR);
        append(b, range == null, Devices.REV2M);
        append(b, !sparesOnly && !dev.driveReady(), "driveMotors");
        append(b, dev.motorEhSpare == null, Devices.MOTOR_EH_SPARE);
        append(b, dev.servoSpare == null, Devices.SERVO_SPARE);
        append(b, dev.crServoSpare == null, Devices.CR_SERVO_SPARE);
        return b.toString();
    }

    private static void append(StringBuilder b, boolean missing, String name) {
        if (missing) {
            b.append(b.length() == 0 ? "" : ";").append(name);
        }
    }
}
