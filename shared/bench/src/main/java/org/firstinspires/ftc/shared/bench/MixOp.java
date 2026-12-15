package org.firstinspires.ftc.shared.bench;

import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;

/**
 * One hub transaction of an FL-02 synthetic loop ({@link TxMix}). {@link #costKey} is the matching
 * {@code txCostsMs} key ({@code FieldLabKeys.Tx}), so the sim charges each op at its measured FL-01 cost.
 */
public enum MixOp {
    /** Control Hub bulk read. */
    BULK_CH(Tx.BULK_CH),
    /** Expansion Hub bulk read. */
    BULK_EH(Tx.BULK_EH),
    /** Pinpoint update (every loop). */
    I2C_PINPOINT(Tx.I2C_PINPOINT),
    /** One hub IMU transaction; the paced IMU read is two (the angles and the rate, as Queen Bee's IMU IO). */
    I2C_IMU(Tx.I2C_IMU),
    /** Color V3 read (BUSY: every loop). */
    I2C_COLOR_V3(Tx.I2C_COLOR_V3),
    /** The front REV 2m result-ready status poll (paced). */
    I2C_REV2M_STATUS(Tx.I2C_REV2M_STATUS),
    /** Battery voltage read (paced). */
    BATTERY_READ(Tx.BATTERY_READ),
    /** Motor power write on the Control Hub. */
    WRITE_MOTOR_CH(Tx.WRITE_MOTOR_CH),
    /** Motor power write on the Expansion Hub. */
    WRITE_MOTOR_EH(Tx.WRITE_MOTOR_EH),
    /** Servo position write. */
    WRITE_SERVO(Tx.WRITE_SERVO),
    /** CR servo power write. */
    WRITE_CR_SERVO(Tx.WRITE_CR_SERVO);

    /** The {@code txCostsMs} key of this op. */
    public final String costKey;

    MixOp(String costKey) {
        this.costKey = costKey;
    }
}
