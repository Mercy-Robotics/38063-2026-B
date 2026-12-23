package org.firstinspires.ftc.teamcode.core;

public enum TxKind {
    /** One hub bulk read. */
    BULK,
    /** Motor power, servo position, CR servo power, or LED. */
    WRITE,
    I2C_READ,
    /** The front REV 2m result-ready poll. */
    I2C_STATUS_POLL,
    /** The front REV 2m range read, only after a ready status. */
    I2C_RANGE_READ,
    /** One {@code SlowWriteQueue} write (mode, PIDF, direction, current alert, Pinpoint setting). */
    SLOW_WRITE,
    /** One bulk read while the Expansion Hub is quarantined. */
    EH_PROBE,
    /** Robot Check only; match OpModes never read current. */
    CURRENT_READ
}
