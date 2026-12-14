package org.firstinspires.ftc.teamcode.io;

/**
 * Two continuous 25-4 servos, CH servo 0 and 1, and the Through Bore (ARCHITECTURE.md 6.2, 6.5).
 */
public interface TurretIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(TurretInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(TurretOutputs out);
}
