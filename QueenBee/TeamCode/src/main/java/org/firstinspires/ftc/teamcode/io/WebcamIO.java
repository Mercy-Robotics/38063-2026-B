package org.firstinspires.ftc.teamcode.io;

/**
 * Front UVC webcam on CH USB 2.0. The pipeline and the USB question stay open.
 */
public interface WebcamIO {
    /** Fills {@code in} from hardware, a sim plant, or a log record. Never throws. */
    void updateInputs(WebcamInputs in);

    /** Sends (hardware), integrates (sim), or records only (replay). Never throws. */
    void applyOutputs(WebcamOutputs out);
}
