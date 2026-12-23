package org.firstinspires.ftc.teamcode.io;

/**
 * OpMode timer and phase. The Driver Station screen is.
 */
public interface MatchIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(MatchInputs in);
}
