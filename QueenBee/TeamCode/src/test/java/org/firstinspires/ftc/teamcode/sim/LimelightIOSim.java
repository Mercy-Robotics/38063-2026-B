package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;

/**
 * The Limelight 3A (USB, so no hub transaction). With {@link SimWorld.Options#tags} off (the M1 and M2 runs, so their
 * logs keep every bit): connected, a new frame every 20 ms [est], no tags. With it on (M3): the newest result of the
 * world's {@link TagCamera} (projected corners, no-crosshair angles, latencies, hub stamp, frame key, dropouts and
 * reboots); the camera never solves a pose.
 */
public final class LimelightIOSim implements LimelightIO {
    static final long FRAME_NS = 20_000_000L;

    private final SimBus bus;
    private int pipeline;

    LimelightIOSim(SimBus bus) {
        this.bus = bus;
    }

    @Override
    public void updateInputs(LimelightInputs in) {
        long now = bus.world.nowNs();
        if (bus.world.tagCamera != null) {
            bus.world.tagCamera.read(now, pipeline, in);
            return;
        }
        in.connected = true;
        in.valid = false;
        in.frameKey = now / FRAME_NS;
        in.pipeline = pipeline;
        in.hubStampNs = in.frameKey * FRAME_NS;
        in.stalenessMs = (now - in.hubStampNs) * 1e-6;
        in.captureLatencyMs = 0.0;
        in.targetingLatencyMs = 0.0;
        in.readNs = now;
        in.tagCount = 0;
        in.botposeTagCount = 0;
    }

    @Override
    public void applyOutputs(LimelightOutputs out) {
        if (out.pipeline >= 0) {
            pipeline = out.pipeline; // -1 asks for no change (the hardware also switches only in INIT)
        }
    }
}
