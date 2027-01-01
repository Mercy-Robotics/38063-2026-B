package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.io.RearWebcamIO;
import org.firstinspires.ftc.teamcode.io.RearWebcamInputs;
import org.firstinspires.ftc.teamcode.io.RearWebcamOutputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.sim.perception.SimWebcamModel;

/**
 * The rear webcam: absent unless the world has a model for it. {@code -DrearDiesS=t}: its frames stop at t (s).
 * Cheaper ways to run it: {@code -DrearFps=5}, and {@code -DrearRoom=true} (off while the robot holds 4 balls).
 */
final class RearWebcamIOSim implements RearWebcamIO {
    private static final double DIES_S = Double.parseDouble(System.getProperty("rearDiesS", "1e9"));
    private static final int FPS = Integer.getInteger("rearFps", 99);
    private static final boolean ROOM = Boolean.getBoolean("rearRoom");
    private final SimWorld world;
    private final WebcamOutputs out = new WebcamOutputs();

    RearWebcamIOSim(SimWorld world) {
        this.world = world;
    }

    @Override
    public void updateInputs(RearWebcamInputs in) {
        in.present = world != null && world.rearWebcamModel != SimWebcamModel.NONE;
        if (in.present && out.enabled && world.nowS() < DIES_S) {
            in.streaming = true;
            in.fps = 30.0;
            world.rearWebcamModel.capture(world, in.balls);
        } else if (in.present && world.nowS() >= DIES_S) {
            in.streaming = false;
            in.failed = true;
            in.balls.connected = false;
        }
    }

    @Override
    public void applyOutputs(RearWebcamOutputs o) {
        out.enabled = o.enabled && !(ROOM && world.balls().controlled() >= 4);
        out.mode = WebcamOutputs.MODE_BALLS;
        out.fpsCap = Math.min(FPS, o.ballFpsCap);
        if (world != null) {
            world.rearWebcamModel.apply(out);
        }
    }
}
