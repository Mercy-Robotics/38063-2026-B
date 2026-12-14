package org.firstinspires.ftc.teamcode.io;

/**
 * Control Hub IMU (ARCHITECTURE.md 6.2): heading cross-check and tilt. Never followed after a disagreement unless the
 * frozen and identity-quaternion readings are rejected first (AUTO-SPIN.md 6.1).
 */
public interface ImuIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(ImuInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(ImuOutputs out);
}
