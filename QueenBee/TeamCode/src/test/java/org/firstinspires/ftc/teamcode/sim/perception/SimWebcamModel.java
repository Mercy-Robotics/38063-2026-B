package org.firstinspires.ftc.teamcode.sim.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/** The sim webcam's picture of the world. {@link #NONE}, the default, reports no frame. */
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
