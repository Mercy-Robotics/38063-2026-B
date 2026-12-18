package org.firstinspires.ftc.teamcode.sim.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * The sim webcam's eyes (AUTONOMY.md 11; lane B builds {@code GeometricWebcam}): projects the true balls, agents, and
 * FLOWER stacks through the camera model with the mount pitch, frame rate, latency, noise, occlusion, and the false
 * positives the research lists, and fills one frame. {@code WebcamIOSim} calls it while the pipeline is enabled.
 * {@link #NONE} (the default) reports no frame, so every existing run is unchanged. Contract file: only the integrator
 * changes it.
 */
public interface SimWebcamModel {
    /** Fills {@code in} with the newest frame at the world's time; false (and {@code in} untouched) when none is new. */
    boolean capture(SimWorld world, WebcamInputs in);

    /** The loop's webcam outputs (mode, frame-rate cap, FLOWER box). */
    void apply(WebcamOutputs out);

    SimWebcamModel NONE = new SimWebcamModel() {
        @Override
        public boolean capture(SimWorld world, WebcamInputs in) {
            return false;
        }

        @Override
        public void apply(WebcamOutputs out) {
        }
    };
}
