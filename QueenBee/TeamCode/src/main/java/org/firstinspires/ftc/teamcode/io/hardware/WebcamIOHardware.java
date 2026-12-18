package org.firstinspires.ftc.teamcode.io.hardware;

import android.util.Size;

import java.util.concurrent.TimeUnit;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.WhiteBalanceControl;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.Mailbox;
import org.firstinspires.ftc.teamcode.io.WebcamIO;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * The front webcam (CH USB; ARCHITECTURE.md 6.2, AUTONOMY.md 5.3; lane B). With a {@link WebcamName} it builds one
 * VisionPortal at 320 x 240 MJPEG with live view off (R704: no stream in competition) and the {@link BallColorProcessor};
 * step 3 copies the newest published frame (detections, signs, free-space scan, FLOWER counts, {@code captureNs},
 * {@code frameKey}, {@code procNs}) from the processor's {@link Mailbox} into {@link WebcamInputs}, and leaves the last
 * frame in place when none is new (the world sees a new frame by its key). {@link #applyOutputs} sets the processor's
 * mode, frame-rate cap, and FLOWER box, switches the processor on and off with {@code setProcessorEnabled} (streaming is
 * never stopped mid-match: about 1 s to resume), and locks exposure, gain, and white balance once the camera streams
 * [VERIFY each C270 control, FL-VIS-3]. Without a camera it reports connected-only (the M1 form). Never throws.
 */
public final class WebcamIOHardware implements WebcamIO {
    private final boolean present;
    private final BallColorProcessor processor;
    private final VisionPortal portal;
    private final int exposureMs;
    private final int gain;
    private final int whiteBalanceK;
    private boolean processorOn = true;
    private boolean controlsLocked;
    private int lockTries;

    /** Connected-only (no pipeline): the M1 form, and the fallback when the portal cannot be built. */
    WebcamIOHardware(boolean present) {
        this.present = present;
        this.processor = null;
        this.portal = null;
        this.exposureMs = 0;
        this.gain = 0;
        this.whiteBalanceK = 0;
    }

    /**
     * The pipeline on webcam {@code name} with the configured camera model and the {@code Perception.*} tunables read
     * once here (setup). A portal that fails to build leaves a connected-only webcam.
     */
    public WebcamIOHardware(WebcamName name) {
        TuningView view = new TuningShadow();
        BallColorProcessor proc = null;
        VisionPortal vp = null;
        boolean ok = false;
        if (name != null) {
            try {
                proc = new BallColorProcessor(CameraModel.fromConfig(view), view);
                vp = new VisionPortal.Builder()
                        .setCamera(name)
                        .setCameraResolution(new Size(CameraModel.WIDTH_PX, CameraModel.HEIGHT_PX))
                        .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                        .enableLiveView(false)
                        .setAutoStopLiveView(true)
                        .addProcessor(proc)
                        .build();
                ok = true;
            } catch (Throwable t) {
                proc = null;
                vp = null;
            }
        }
        this.present = name != null;
        this.processor = ok ? proc : null;
        this.portal = ok ? vp : null;
        this.exposureMs = readInt(view, "Perception.EXPOSURE_MS", 10);
        this.gain = readInt(view, "Perception.GAIN", 60);
        this.whiteBalanceK = readInt(view, "Perception.WHITE_BALANCE_K", 4600);
    }

    private static int readInt(TuningView view, String name, int fallback) {
        int slot = view.slotOf(name, 0);
        return slot >= 0 ? view.getInt(slot) : fallback;
    }

    @Override
    public void updateInputs(WebcamInputs in) {
        in.connected = present;
        if (processor == null) {
            in.count = 0;
            return;
        }
        Mailbox<WebcamInputs> box = processor.mailbox();
        if (box.poll()) {
            PixelRules.copyFrame(box.read(), in);
            in.connected = present;
        }
    }

    @Override
    public void applyOutputs(WebcamOutputs out) {
        if (processor == null || portal == null) {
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
            if (!controlsLocked && lockTries < 200 && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                lockTries++;
                controlsLocked = lockControls();
            }
        } catch (Throwable t) {
            // Never throws: a camera control the C270 refuses leaves auto exposure on (logged by the FieldLab card).
            controlsLocked = true;
        }
    }

    private boolean lockControls() {
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure != null) {
            exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure(exposureMs, TimeUnit.MILLISECONDS);
        }
        GainControl g = portal.getCameraControl(GainControl.class);
        if (g != null) {
            g.setGain(gain);
        }
        WhiteBalanceControl wb = portal.getCameraControl(WhiteBalanceControl.class);
        if (wb != null) {
            wb.setMode(WhiteBalanceControl.Mode.MANUAL);
            wb.setWhiteBalanceTemperature(whiteBalanceK);
        }
        return true;
    }

    /** Closes the portal and frees the processor's native memory (OpMode stop). Never throws. */
    public void close() {
        try {
            if (portal != null) {
                portal.close();
            }
            if (processor != null) {
                processor.release();
            }
        } catch (Throwable t) {
            // closing is best effort
        }
    }

    /** True when the pipeline runs (a portal was built). */
    public boolean pipeline() {
        return processor != null;
    }
}
