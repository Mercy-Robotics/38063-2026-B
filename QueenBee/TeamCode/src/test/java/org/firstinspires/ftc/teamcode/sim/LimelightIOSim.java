package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * Limelight 3A on USB. With tags off: connected, a frame every 20 ms [est], no tags. With tags on: the {@link
 * TagCamera} result; it never solves a pose.
 */
public final class LimelightIOSim implements LimelightIO {
    static final long FRAME_NS = 20_000_000L;
    static final int APRILTAG = 0;

    private final SimBus bus;
    private final MatchIOSim match;
    private int pipeline;

    LimelightIOSim(SimBus bus, MatchIOSim match, int startPipeline) {
        this.bus = bus;
        this.match = match;
        pipeline = startPipeline;
    }

    /** The camera restarts on another pipeline. */
    void restartOn(int p) {
        pipeline = p;
    }

    @Override
    public void updateInputs(LimelightInputs in) {
        long now = bus.world.nowNs();
        if (bus.world.tagCamera != null) {
            bus.world.tagCamera.read(now, pipeline, in);
            if (pipeline != APRILTAG) {
                in.valid = false;
                in.tagCount = 0;
                in.botposeTagCount = 0;
            }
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
        if (out.pipeline >= 0 && match.phase == MatchInputs.Phase.INIT) { // like the hardware
            pipeline = out.pipeline;
        }
    }
}
