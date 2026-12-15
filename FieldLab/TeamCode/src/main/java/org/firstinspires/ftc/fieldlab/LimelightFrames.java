package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

/**
 * New-frame polling of the Limelight for FL-09 and FL-10: {@link #poll()} is true once per new frame (its timestamp
 * changed), and the frame's fields stay readable until the next new frame. The pipeline index is picked in INIT with the
 * D-pad (default 0 [VERIFY which of the team's pipelines is AprilTag 36h11]); FieldLab switches to it at START and never
 * changes a Limelight setting (the session ends with a power cycle, so the camera is back on its default pipeline).
 */
final class LimelightFrames {
    static final int MAX_PIPELINE = 9;

    private final Limelight3A ll;
    private LLResult r;
    private List<LLResultTypes.FiducialResult> tags;
    private double lastStamp = Double.NaN;
    private long readNs;
    private long frames;
    private String state = "not started";

    LimelightFrames(Limelight3A ll) {
        this.ll = ll;
    }

    boolean present() {
        return ll != null;
    }

    /** Starts polling on the picked pipeline (a blocking HTTP call: START only). */
    void start(int pipeline) {
        if (ll == null) {
            state = "absent";
            return;
        }
        try {
            ll.pipelineSwitch(pipeline);
            ll.start();
            state = "running, pipeline " + pipeline;
        } catch (Exception e) {
            state = "start failed: " + e.getClass().getSimpleName();
        }
    }

    void stop() {
        if (ll != null) {
            try {
                ll.stop();
            } catch (Exception e) {
                // Ending anyway.
            }
        }
    }

    /** True when a new frame arrived since the last true. */
    boolean poll() {
        if (ll == null) {
            return false;
        }
        try {
            LLResult n = ll.getLatestResult();
            long t = System.nanoTime();
            if (n == null || n.getTimestamp() == lastStamp) {
                return false;
            }
            r = n;
            readNs = t;
            lastStamp = n.getTimestamp();
            tags = n.getFiducialResults();
            frames++;
            return true;
        } catch (Exception e) {
            state = "read failed: " + e.getClass().getSimpleName();
            return false;
        }
    }

    long readNs() {
        return readNs;
    }

    long frames() {
        return frames;
    }

    LLResult result() {
        return r;
    }

    /** The frame key: the result timestamp's bits, kept bit-exact. */
    long frameKey() {
        return Double.doubleToRawLongBits(r.getTimestamp());
    }

    int tagCount() {
        return tags == null ? 0 : tags.size();
    }

    LLResultTypes.FiducialResult tag(int i) {
        return tags.get(i);
    }

    boolean connected() {
        try {
            return ll != null && ll.isConnected();
        } catch (Exception e) {
            return false;
        }
    }

    String state() {
        return state + (ll != null ? (connected() ? ", connected" : ", NOT CONNECTED") : "");
    }
}
