package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel;

/**
 * The webcam: connected, no detections (G23), unless the world has a webcam model ({@code SimWorld.webcamModel},
 * AUTONOMY.md 11) and the pipeline is enabled, when the model fills the frame. USB, so no hub transaction.
 */
public final class WebcamIOSim implements WebcamIO {
    private final SimWorld world;
    private boolean enabled;

    WebcamIOSim(SimWorld world) {
        this.world = world;
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        in.connected = true;
        SimWebcamModel model = world != null ? world.webcamModel : SimWebcamModel.NONE;
        if (model != SimWebcamModel.NONE) {
            if (enabled) {
                model.capture(world, in);
            }
            return;
        }
        in.count = 0;
        in.frameKey = 0;
        in.captureNs = 0;
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        enabled = out.enabled;
        if (world != null) {
            world.webcamModel.apply(out);
        }
    }

    boolean enabled() {
        return enabled;
    }
}
