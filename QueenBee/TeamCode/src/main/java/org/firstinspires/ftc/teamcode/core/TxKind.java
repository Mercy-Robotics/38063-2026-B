package org.firstinspires.ftc.teamcode.core;

/** Kinds of hub transaction counted by {@link TxCounter} (ARCHITECTURE.md 5.4). */
public enum TxKind {
    /** One hub bulk read (CH or EH). */
    BULK,
    /** One output write (motor power, servo position, CR servo power, LED). */
    WRITE,
    /** One plain I2C read (Pinpoint, S1 Color V3, hub IMU, battery). */
    I2C_READ,
    /** The front REV 2m result-ready status poll (ARCHITECTURE.md 5.5). */
    I2C_STATUS_POLL,
    /** The front REV 2m range read, only after a ready status. */
    I2C_RANGE_READ,
    /** One {@code SlowWriteQueue} write (mode, PIDF, direction, current alert, Pinpoint setting). */
    SLOW_WRITE,
    /** One EH probe bulk read while the EH is quarantined (ARCHITECTURE.md 7.2). */
    EH_PROBE,
    /** One motor current read (Robot Check only; match OpModes never read current). */
    CURRENT_READ
}
