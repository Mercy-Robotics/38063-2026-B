package org.firstinspires.ftc.teamcode.io;

/**
 * Flywheel 5203 (EH motor 0, encoder 0) and hood Axon (CH servo 2, feedback CH analog 2) (ARCHITECTURE.md 6.2).
 */
public interface ShooterIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(ShooterInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(ShooterOutputs out);
}
