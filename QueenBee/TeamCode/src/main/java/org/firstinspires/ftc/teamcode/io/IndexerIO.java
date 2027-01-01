package org.firstinspires.ftc.teamcode.io;

/**
 * Indexer 5203 3.7:1 (EH motor 3), gate crank 25-4 CR (CH servo 3), escapement Axon MINI MK2 (CH servo 4 through
 * SPM 4), S1 (CH I2C 1), S2 (CH digital 3).
 */
public interface IndexerIO extends LoggedDevice<IndexerInputs, IndexerOutputs> {
    /** S1's name in {@link org.firstinspires.ftc.teamcode.core.Faults}. */
    String S1_DEVICE = "S1 Color V3";
}
