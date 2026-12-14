package org.firstinspires.ftc.teamcode.io;

/**
 * Limelight 3A on CH USB 3.0, on the turret (ARCHITECTURE.md 6.2). The SDK poller thread fills the result; step 3
 * copies primitives into {@link LimelightInputs} (the copy is the logged input).
 */
public interface LimelightIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(LimelightInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(LimelightOutputs out);
}
