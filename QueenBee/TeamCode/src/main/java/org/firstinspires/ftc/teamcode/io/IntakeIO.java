package org.firstinspires.ftc.teamcode.io;

/**
 * Intake 5203 5.2:1 (EH motor 2), visor Axon (CH servo 4, feedback CH analog 1), S3 laser (CH analog 0)
 * (ARCHITECTURE.md 6.2).
 */
public interface IntakeIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(IntakeInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(IntakeOutputs out);
}
