package org.firstinspires.ftc.teamcode.io;

/**
 * Lift 5203 13.7:1, EH motor 1, encoder 1 (ARCHITECTURE.md 6.2).
 */
public interface LiftIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(LiftInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(LiftOutputs out);
}
