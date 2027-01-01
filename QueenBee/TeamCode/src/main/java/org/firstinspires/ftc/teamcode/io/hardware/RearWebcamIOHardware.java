package org.firstinspires.ftc.teamcode.io.hardware;

import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.RearWebcamIO;
import org.firstinspires.ftc.teamcode.io.RearWebcamInputs;
import org.firstinspires.ftc.teamcode.io.RearWebcamOutputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;

/**
 * The rear webcam: a second VisionPortal at 640 x 480 MJPEG with the ball processor only. The front webcam comes first:
 * the rear portal closes, for the whole OpMode, when it does not stream in time, when its frames stop, or when the front
 * drops under {@link #FRONT_MIN_FPS}.
 */
public final class RearWebcamIOHardware implements RearWebcamIO {
    static final double FRONT_MIN_FPS = 20.0;
    private static final double STREAM_TIMEOUT_S = 3.0;
    private static final double SLOW_S = 1.0;
    private static final double STALE_S = 0.25;

    private final HardwareLoop loop;
    private final Faults faults;
    private final Watch watch = new Watch();
    private WebcamIOHardware front;
    private BallColorProcessor processor;
    private VisionPortal portal;
    private final boolean present;
    private boolean controlsLocked;
    private boolean on = true;

    /** {@code name} null: not configured, or its mount pose is unknown. */
    RearWebcamIOHardware(WebcamName name, HardwareLoop loop, Faults faults) {
        this.loop = loop;
        this.faults = faults;
        present = name != null;
        if (!present) {
            return;
        }
        try {
            BallColorProcessor p = new BallColorProcessor(CameraModel.rearFromConfig());
            p.configure(WebcamOutputs.MODE_BALLS, RearWebcamOutputs.BALL_FPS, -1, 0.0, 0.0, 0.0, 0.0);
            portal = new VisionPortal.Builder()
                    .setCamera(name)
                    .setCameraResolution(new Size(640, 480))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .setAutoStopLiveView(true)
                    .addProcessor(p)
                    .build();
            processor = p;
        } catch (Throwable t) {
            faults.fault(faults.register("REAR_CAM_NO_STREAM"));
        }
    }

    void yieldTo(WebcamIOHardware front) {
        this.front = front;
    }

    @Override
    public void updateInputs(RearWebcamInputs in) {
        in.present = present;
        in.streaming = false;
        in.failed = present && processor == null;
        if (processor == null) {
            in.balls.connected = false;
            in.balls.count = 0;
            return;
        }
        try {
            in.streaming = portal.getCameraState() == VisionPortal.CameraState.STREAMING;
            in.fps = portal.getFps();
            if (processor.mailbox().poll()) {
                PixelRules.copyFrame(processor.mailbox().read(), in.balls);
            }
            String fault = watch.check(loop.nowNs() * 1e-9, in.streaming, in.balls.frameKey, on, front.fps());
            if (fault != null) {
                faults.fault(faults.register(fault));
                close();
                in.streaming = false;
                in.failed = true;
                in.balls.connected = false;
            }
        } catch (Throwable t) {
            in.balls.connected = false;
        }
    }

    @Override
    public void applyOutputs(RearWebcamOutputs out) {
        if (processor == null) {
            return;
        }
        try {
            processor.configure(out.enabled ? WebcamOutputs.MODE_BALLS : WebcamOutputs.MODE_OFF, out.ballFpsCap, -1, 0.0, 0.0,
                    0.0, 0.0);
            if (on != out.enabled) {
                portal.setProcessorEnabled(processor, out.enabled);
                on = out.enabled;
            }
            if (!controlsLocked && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                controlsLocked = true;
                WebcamIOHardware.lockControls(portal);
            }
        } catch (Throwable t) {
            // a camera control the C270 refuses leaves auto exposure on
        }
    }

    /** Closes the portal and frees the processor's native memory. */
    void close() {
        try {
            if (processor != null) {
                BallColorProcessor p = processor;
                processor = null;
                portal.close();
                p.release();
            }
        } catch (Throwable t) {
            // closing is best effort
        }
    }

    /** Decides when the rear webcam must go. */
    static final class Watch {
        private double firstS = Double.NaN;
        private double frontOkS = Double.NaN;
        private double newS = Double.NaN;
        private long key;

        /** The fault to close on, or null; {@code frontFps} NaN while the front does not stream. */
        String check(double tS, boolean streaming, long frameKey, boolean on, double frontFps) {
            if (Double.isNaN(firstS)) {
                firstS = tS;
            }
            if (!streaming) {
                newS = Double.NaN;
                return tS - firstS > STREAM_TIMEOUT_S ? "REAR_CAM_NO_STREAM" : null;
            }
            if (!(frontFps < FRONT_MIN_FPS) || Double.isNaN(frontOkS)) {
                frontOkS = tS;
            }
            if (tS - frontOkS > SLOW_S) {
                return "REAR_CAM_STARVES_FRONT";
            }
            if (!on || frameKey != key || Double.isNaN(newS)) {
                key = frameKey;
                newS = tS;
            }
            return frameKey > 0 && tS - newS > STALE_S ? "REAR_CAM_STALE" : null;
        }
    }
}
