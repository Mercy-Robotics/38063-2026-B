package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;

/**
 * The front webcam (CH USB 2.0; ARCHITECTURE.md 6.2, M1-PLAN.md G23): connected-only in M1. The ball pipeline and the USB
 * 2.0 question (README decision 4) are a later milestone, so no frame is read and the detection count is 0. Never throws.
 */
public final class WebcamIOHardware implements WebcamIO {
    private final boolean present;

    WebcamIOHardware(boolean present) {
        this.present = present;
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        in.connected = present;
        in.count = 0;
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        // M1: no pipeline to enable (G23).
    }
}
