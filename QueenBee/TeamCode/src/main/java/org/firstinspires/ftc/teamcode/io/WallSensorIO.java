package org.firstinspires.ftc.teamcode.io;

/**
 * Front REV 2m (CH I2C 2); left (CH analog 3), right (EH analog 1), and rear (EH analog 3) goBILDA lasers
 * (ARCHITECTURE.md 6.2).
 */
public interface WallSensorIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(WallSensorInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(WallSensorOutputs out);
}
