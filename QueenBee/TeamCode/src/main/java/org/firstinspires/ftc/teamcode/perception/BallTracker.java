package org.firstinspires.ftc.teamcode.perception;

import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.world.WorldTable;

/**
 * Webcam detections to ball tracks (AUTONOMY.md 4.1; lane B): nearest-neighbor association within a gate, two-frame
 * confirmation, decay in and out of view, pickups removed by S2. SKELETON. At most 16 detections x 48 tracks per frame;
 * zero allocation.
 */
public final class BallTracker {
    private final CameraModel camera;

    public BallTracker(CameraModel camera) {
        this.camera = camera;
    }

    /**
     * Folds one frame into {@code out}'s ball arrays. {@code poseAtCapture} is (x, y, heading) at the frame's capture
     * time; {@code nowS} is match time. Returns the number of detections associated.
     */
    public int update(WebcamInputs frame, double[] poseAtCapture, double nowS, WorldTable out) {
        return 0; // lane B
    }

    public CameraModel camera() {
        return camera;
    }
}
