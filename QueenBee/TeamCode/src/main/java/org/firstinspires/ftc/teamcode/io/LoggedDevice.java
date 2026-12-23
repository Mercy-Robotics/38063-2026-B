package org.firstinspires.ftc.teamcode.io;

/** A device whose readings and commands are logged. Neither method throws. */
public interface LoggedDevice<I, O> {
    /** Fills {@code in} from hardware, a sim plant, or a log record. */
    void updateInputs(I in);

    /** Sends (hardware), integrates (sim), or records only (replay). */
    void applyOutputs(O out);
}
