package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The Limelight 3A (CH USB): copies the SDK poller thread's latest result, no hub transaction [MEASURE FL-01 that the SDK
 * getters do not allocate]. The frame key is the result's timestamp, kept bit-exact because only equality is used.
 * <p>
 * {@code pipelineSwitch} is a blocking HTTP POST on the calling thread (a 15 s read timeout), so it runs only in INIT, once
 * per {@link #SWITCH_PERIOD_S}, and at most {@link #SWITCH_MAX_TRIES} times per requested pipeline.
 */
public final class LimelightIOHardware implements LimelightIO {
    private final Dev.Limelight dev;
    private final HardwareLoop loop;
    private final Faults faults;
    private final int id;
    /** Seconds between two pipeline-switch tries (loop clock). */
    static final double SWITCH_PERIOD_S = 1.0;
    /** Tries per requested pipeline before giving up for the OpMode. */
    static final int SWITCH_MAX_TRIES = 3;

    private int sentPipeline = -1;
    private int triedPipeline = -1;
    private int tries;
    private double lastTryS = Double.NEGATIVE_INFINITY;

    LimelightIOHardware(Dev.Limelight dev, HardwareLoop loop, Faults faults) {
        this.dev = dev;
        this.loop = loop;
        this.faults = faults;
        this.id = faults.register("Limelight");
        if (dev == null) {
            faults.setConnected(id, false);
        }
    }

    @Override
    public void updateInputs(LimelightInputs in) {
        in.readNs = loop.nowNs();
        if (dev == null) {
            in.connected = false;
            clear(in);
            return;
        }
        try {
            in.connected = dev.connected();
            if (!dev.poll()) {
                clear(in);
                return;
            }
            in.valid = dev.valid();
            in.frameKey = Double.doubleToRawLongBits(dev.timestamp());
            in.pipeline = dev.pipelineIndex();
            in.hubStampNs = dev.hubStampNs();
            in.stalenessMs = dev.stalenessMs();
            in.captureLatencyMs = dev.captureLatencyMs();
            in.targetingLatencyMs = dev.targetingLatencyMs();
            int n = Math.min(LimelightInputs.MAX_TAGS, dev.fiducialCount());
            for (int i = 0; i < n; i++) {
                in.tagId[i] = dev.fiducialId(i);
                in.txDeg[i] = dev.txDeg(i);
                in.tyDeg[i] = dev.tyDeg(i);
                in.txNcDeg[i] = dev.txNcDeg(i);
                in.tyNcDeg[i] = dev.tyNcDeg(i);
                in.taPct[i] = dev.areaPct(i);
                for (int k = 0; k < 4; k++) {
                    in.cornerX[i * 4 + k] = dev.corner(i, k, 0);
                    in.cornerY[i * 4 + k] = dev.corner(i, k, 1);
                }
            }
            in.tagCount = n;
            for (int k = 0; k < in.stddevMt1.length; k++) {
                in.stddevMt1[k] = dev.stddevMt1(k);
            }
            in.botposeTagCount = dev.botposeTagCount();
            for (int k = 0; k < in.botpose.length; k++) {
                in.botpose[k] = k < 3 ? dev.botpose(k) : Double.NaN;
            }
            faults.setConnected(id, in.connected);
        } catch (Throwable t) {
            in.connected = false;
            clear(in);
            faults.fault(id);
        }
    }

    private static void clear(LimelightInputs in) {
        in.valid = false;
        in.tagCount = 0;
    }

    @Override
    public void applyOutputs(LimelightOutputs out) {
        if (dev == null || out.pipeline < 0 || out.pipeline == sentPipeline
                || loop.phase != MatchInputs.Phase.INIT) {
            return;
        }
        if (out.pipeline != triedPipeline) {
            triedPipeline = out.pipeline;
            tries = 0;
        }
        if (tries >= SWITCH_MAX_TRIES || loop.tS - lastTryS < SWITCH_PERIOD_S) {
            return;
        }
        tries++;
        lastTryS = loop.tS;
        try {
            if (dev.pipelineSwitch(out.pipeline)) {
                sentPipeline = out.pipeline;
            } else {
                faults.fault(id);
            }
        } catch (Throwable t) {
            faults.fault(id);
        }
    }
}
