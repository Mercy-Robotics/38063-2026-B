package org.firstinspires.ftc.teamcode.io;

/**
 * Indexer 5203 3.7:1 (EH motor 3), gate crank 25-4 CR (CH servo 3), escapement Axon MINI MK2 (CH servo 4 through
 * SPM 4), S1 (CH I2C 1), S2 (CH digital 3) (ARCHITECTURE.md 6.2).
 */
public interface IndexerIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(IndexerInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(IndexerOutputs out);
}
