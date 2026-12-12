package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import java.util.ArrayList;
import java.util.List;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;
import org.firstinspires.ftc.teamcode.queenbee.logic.vision.LimelightTracker;
import org.firstinspires.ftc.teamcode.queenbee.logic.vision.TagObservation;

/**
 * Cameras. Limelight 3A (CH USB 3.0, on the turret, AprilTags only during play): every tag of the latest result (ID, tx, ty
 * without the crosshair offset) and the frame's age, so {@code logic.vision.LimelightTracker} can match it to the pose and turret
 * angle at capture time. Age = staleness (time since the hub received it) + capture latency + targeting latency +
 * {@code Vision.EXTRA_LATENCY_MS}, measured when the result is read and then referred back to the loop start (the time the
 * caller passes as {@code loopStartNanos}, on the same clock as its {@code nowSec}), so the I2C reads before it do not bias the
 * capture time. A frame is keyed on the Limelight's own frame timestamp ({@code LLResult.getTimestamp()}), so a result polled
 * twice (poll faster than the AprilTag frame rate) is processed once. The front webcam (CH USB 2.0, color blobs for the G408 guard, the FLOWER NECTAR check, and the
 * side-shed check) is a PLACEHOLDER: it reports "not healthy" until a VisionPortal ColorBlobLocator pipeline is written and
 * benched.
 */
public final class VisionSubsystem {
    private final Limelight3A limelight;
    private LimelightTracker.Frame frame;
    private int tags;
    private List<TagObservation> lastTags = new ArrayList<>();

    public VisionSubsystem(Devices d) {
        limelight = d.get(Limelight3A.class, HardwareNames.LIMELIGHT);
    }

    /** Starts the Limelight on the AprilTag pipeline (INIT). */
    public void start() {
        if (limelight == null) {
            return;
        }
        try {
            limelight.pipelineSwitch(QueenBeeConstants.Vision.LIMELIGHT_PIPELINE);
            limelight.start();
        } catch (Throwable ignored) {
            // camera not answering: no fixes, so the fire permit stays closed (unless REQUIRE_FIX_TO_FIRE is off)
        }
    }

    /** Reads the latest result. {@code loopStartNanos}: {@link System#nanoTime()} at the loop start (when nowSec was taken). */
    public void read(long loopStartNanos) {
        frame = null;
        tags = 0;
        lastTags = new ArrayList<>();
        if (limelight == null) {
            return;
        }
        try {
            LLResult r = limelight.getLatestResult();
            long readNanos = System.nanoTime();
            if (r != null && r.isValid() && r.getStaleness() < QueenBeeConstants.Vision.MAX_STALENESS_MS) {
                List<TagObservation> list = new ArrayList<>();
                List<LLResultTypes.FiducialResult> fr = r.getFiducialResults();
                if (fr != null) {
                    for (LLResultTypes.FiducialResult f : fr) {
                        list.add(new TagObservation(f.getFiducialId(), f.getTargetXDegreesNoCrosshair(),
                                f.getTargetYDegreesNoCrosshair()));
                    }
                }
                tags = list.size();
                lastTags = list;
                double ageMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency()
                        + QueenBeeConstants.Vision.EXTRA_LATENCY_MS;
                // Age at the loop start: the read came this long after it.
                double sinceLoopStartMs = Math.max(0.0, (readNanos - loopStartNanos) / 1e6);
                double ts = r.getTimestamp();
                long key = ts != 0.0 ? Double.doubleToLongBits(ts) : r.getControlHubTimeStamp();
                frame = new LimelightTracker.Frame(key, (ageMs - sinceLoopStartMs) / 1000.0, list);
            }
        } catch (Throwable ignored) {
            frame = null;
        }
    }

    public void stop() {
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Throwable ignored) {
                // nothing to do
            }
        }
    }

    /** The latest result as a frame (null if none or stale). The tracker skips a frame it has already seen. */
    public LimelightTracker.Frame frame() {
        return frame;
    }

    /** Reads with the read time as the loop start (diagnostics that do not track the pose). */
    public void read() {
        read(System.nanoTime());
    }

    /** The tags of the latest result (any alliance), for the Port Check page. */
    public List<TagObservation> tags() {
        return lastTags;
    }

    /** Tags in the latest result (any alliance). */
    public int tagsInView() {
        return tags;
    }

    // ---- webcam placeholders ----

    /** PLACEHOLDER: true when the webcam pipeline runs and passes its health check. */
    public boolean webcamHealthy() {
        return false;
    }

    /** PLACEHOLDER: an opponent NECTAR predicted within about 600 mm of the mouth or a pocket. */
    public boolean opponentNearMouth() {
        return false;
    }

    /** PLACEHOLDER: a red or blue blob at the FLOWER bottom on the approach or at the seat. */
    public boolean nectarAtFlower() {
        return false;
    }

    /** PLACEHOLDER: nothing on the side sheds (lift may lower). False while the webcam is not healthy. */
    public boolean shedsClear() {
        return webcamHealthy();
    }
}
