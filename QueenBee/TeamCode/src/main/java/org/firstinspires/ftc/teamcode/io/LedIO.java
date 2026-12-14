package org.firstinspires.ftc.teamcode.io;

/**
 * goBILDA RGB indicator on CH servo 5 (ARCHITECTURE.md 6.2).
 */
public interface LedIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(LedInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(LedOutputs out);
}
