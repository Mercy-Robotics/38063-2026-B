package org.firstinspires.ftc.teamcode.io;

/**
 * Four goBILDA 5203 drive motors, CH motors 0 to 3 (ARCHITECTURE.md 6.2). Outputs are what the logic asked for, after
 * the {@link DriveOutputs} NaN guard; the IO's {@code OutputCache} decides what is sent.
 */
public interface DriveIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(DriveInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(DriveOutputs out);
}
