package org.firstinspires.ftc.teamcode.io;

/** OpMode phase, kind, and alliance. */
public interface MatchIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(MatchInputs in);
}
