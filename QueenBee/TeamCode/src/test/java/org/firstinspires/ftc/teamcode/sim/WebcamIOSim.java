package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;

/** The webcam in M1: connected, no detections (G23). USB, so no hub transaction. */
public final class WebcamIOSim implements WebcamIO {
    private boolean enabled;

    WebcamIOSim() {
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        in.connected = true;
        in.count = 0;
        in.frameKey = 0;
        in.captureNs = 0;
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        enabled = out.enabled;
    }

    boolean enabled() {
        return enabled;
    }
}
