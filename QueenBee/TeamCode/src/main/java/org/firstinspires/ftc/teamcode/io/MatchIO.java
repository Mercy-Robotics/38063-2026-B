package org.firstinspires.ftc.teamcode.io;

/**
 * OpMode timer and phase (ARCHITECTURE.md 6.2). The Driver Station screen is M5.
 */
public interface MatchIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(MatchInputs in);
}
