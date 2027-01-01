package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.concurrent.TimeUnit;

import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.vision.VisionPortal;

import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;

/**
 * The front webcam (CH USB): a VisionPortal at 320 x 240 MJPEG with live view off (R704: no stream in competition) and the
 * {@link BallColorProcessor}. The last frame stays in place when none is new; its {@code frameKey} tells them apart. The
 * processor is switched off, never the stream (about 1 s to resume). Exposure, gain, and white balance are locked once the
 * camera streams [VERIFY each C270 control, FL-VIS-3].
 */
public final class WebcamIOHardware implements WebcamIO {
    private static final int EXPOSURE_MS = 10; // VERIFY
    private static final int GAIN = 60; // VERIFY
    private static final int WHITE_BALANCE_K = 4600; // VERIFY

    private final boolean present;
    /** Both null when there is no pipeline. */
    private BallColorProcessor processor;
    private VisionPortal portal;
    private boolean processorOn = true;
    private boolean controlsLocked;
    private boolean buildFailed;

    /**
     * {@code name} null leaves a webcam that only reports {@code present}. One whose portal fails to build, or whose camera
     * does not open, reads disconnected: see {@link #failed()}.
     */
    WebcamIOHardware(boolean present, WebcamName name) {
        this.present = present;
        if (name == null) {
            return;
        }
        try {
            BallColorProcessor p = new BallColorProcessor(CameraModel.fromConfig());
            portal = new VisionPortal.Builder()
                    .setCamera(name)
                    .setCameraResolution(new Size(CameraModel.WIDTH_PX, CameraModel.HEIGHT_PX))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .setAutoStopLiveView(true)
                    .addProcessor(p)
                    .build();
            processor = p;
        } catch (Throwable t) {
            buildFailed = true;
        }
    }

    /** The camera is in the configuration, but its pipeline did not start (the camera opens in the background). */
    boolean failed() {
        return buildFailed || portal != null && portal.getCameraState() == VisionPortal.CameraState.ERROR;
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        boolean connected = present && !failed();
        in.connected = connected;
        if (processor == null) {
            in.count = 0;
            return;
        }
        Mailbox<WebcamInputs> box = processor.mailbox();
        if (box.poll()) {
            PixelRules.copyFrame(box.read(), in);
            in.connected = connected;
        }
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        if (processor == null) {
            return;
        }
        try {
            boolean on = out.enabled && out.mode != WebcamOutputs.MODE_OFF;
            processor.configure(on ? out.mode : WebcamOutputs.MODE_OFF, out.fpsCap, out.flowerKey, out.flowerBoxX,
                    out.flowerBoxY, out.flowerBoxW, out.flowerBoxH);
            if (on != processorOn) {
                portal.setProcessorEnabled(processor, on);
                processorOn = on;
            }
            if (!controlsLocked && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                lockControls();
                controlsLocked = true;
            }
        } catch (Throwable t) {
            // a camera control the C270 refuses leaves auto exposure on
            controlsLocked = true;
        }
    }

    private void lockControls() {
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure != null) {
            exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
        GainControl g = portal.getCameraControl(GainControl.class);
        if (g != null) {
            g.setGain(GAIN);
        }
        WhiteBalanceControl wb = portal.getCameraControl(WhiteBalanceControl.class);
        if (wb != null) {
            wb.setMode(WhiteBalanceControl.Mode.MANUAL);
            wb.setWhiteBalanceTemperature(WHITE_BALANCE_K);
        }
    }

    /** Closes the portal and frees the processor's native memory (OpMode stop). */
    public void close() {
        try {
            if (processor != null) {
                portal.close();
                processor.release();
            }
        } catch (Throwable t) {
            // closing is best effort
        }
    }
}
