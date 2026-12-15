package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;

import java.io.File;
import java.util.Locale;

/**
 * FL-09 Limelight Latency (TEST-PLAN.md 8.4 FL-09, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 5.1). Part picked in INIT with
 * D-pad left and right, the pipeline index with D-pad up and down (default 0):
 * <ul>
 *   <li><b>a</b> (Read, on blocks): 60 s of frames: capture, targeting, and staleness latencies and the hub stamp
 *       against the read time;</li>
 *   <li><b>c</b> (Read, on blocks): frames per second over 60 s with 1, 2, then 4 tags in view (the screen asks;
 *       {@code part} = {@code c1}, {@code c2}, {@code c4});</li>
 *   <li><b>d</b> (Stand-back, floor, user present, clamp 0.4): turning in place back and forth
 *       {@link TurnSweep#SWEEP_DEG} each side (inside the camera's view) at 30, 60, 90, then 180 deg/s with a
 *       heading-rate loop on the hub IMU: detection rate and bearing noise. Each row carries the IMU's measured rate
 *       and heading offset, so the analyzer files frames by the rate reached and leaves out frames outside the view.
 *       {@code HeadingCheck} (Pinpoint against the hub IMU) is active: a disagreement over 10 deg [est], a bad or
 *       not-READY Pinpoint read, an unreadable IMU heading or rate, or the guard's stall stop (power at least 0.3 for
 *       0.75 s while turning under 5 deg/s) stops the wheels at zero power. The Pinpoint is referenced only after
 *       1 s still.</li>
 * </ul>
 * Part (b), light to detection, waits for a light setup (G10). Rows: one per tag per new frame (a frame with no tag
 * gives one row with {@code id} -1); {@code turnDps} is the part-d nominal rate (0 otherwise), {@code measuredDps} and
 * {@code offDeg} the IMU rate and heading offset at the read (part d only).
 */
@TeleOp(name = "FL-09 Limelight Latency", group = "FieldLab")
public class Fl09LimelightLatency extends FieldLabOpMode {
    static final double PART_S = 60.0;
    static final int[] TAG_COUNTS = {1, 2, 4};
    static final double[] RATES = CardFormat.FL09_TURN_RATES;
    static final double RATE_S = 20.0;
    static final double PAUSE_S = 1.0;
    static final double PROBE_POWER = 0.15;
    static final double PROBE_S = 0.5;

    static final String[] PARTS = {CardFormat.FL09_PART_A, CardFormat.FL09_PART_C, CardFormat.FL09_PART_D};

    private int partPick;
    private int pipeline;
    private String part;
    private LimelightFrames ll;
    private CardFile file;
    private CsvTable.Writer rows;
    private long frameIndex;
    private long phaseStartNs;
    private int phase;
    private int sub;
    private boolean done;
    private String result = "";
    private String note = "";

    // part d
    private final StillCheck still = new StillCheck();
    private final HeadingCheck heading = new HeadingCheck();
    private double yaw0;
    private double gainDpsPerPower;
    private final TurnSweep sweep = new TurnSweep();
    private final StringBuilder notReached = new StringBuilder();
    private double nominalDps;
    private boolean sawNonZero;
    private double pinpointHeading;
    private double imuYaw;
    private double imuRate;

    @Override
    protected String card() {
        return "FL-09 Limelight Latency";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return CardFormat.FL09_PART_D.equals(PARTS[partPick]) ? FieldLabGuard.Kind.STAND_BACK : FieldLabGuard.Kind.READ;
    }

    @Override
    protected FieldLabGuard.Place place() {
        return CardFormat.FL09_PART_D.equals(PARTS[partPick]) ? FieldLabGuard.Place.FLOOR : FieldLabGuard.Place.BLOCKS;
    }

    @Override
    protected int keys() {
        return FieldLabGuard.DPAD;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onInit() {
        ll = new LimelightFrames(dev.limelight);
    }

    @Override
    protected void onInitLoop() {
        boolean changed = false;
        if (guard.pressed(FieldLabGuard.DPAD_LEFT)) {
            partPick = (partPick + PARTS.length - 1) % PARTS.length;
            changed = true;
        }
        if (guard.pressed(FieldLabGuard.DPAD_RIGHT)) {
            partPick = (partPick + 1) % PARTS.length;
            changed = true;
        }
        if (guard.pressed(FieldLabGuard.DPAD_UP)) {
            pipeline = Math.min(LimelightFrames.MAX_PIPELINE, pipeline + 1);
        }
        if (guard.pressed(FieldLabGuard.DPAD_DOWN)) {
            pipeline = Math.max(0, pipeline - 1);
        }
        if (changed) {
            guard.configure(kind(), place(), keys()); // a new part asks its own place prompt again
        }
    }

    @Override
    protected void onStart() {
        part = PARTS[partPick];
        if (CardFormat.FL09_PART_D.equals(part)) {
            guard.setClamp(FieldLabGuard.TURN_CLAMP);
        }
        ll.start(pipeline);
        file = CardFile.open(CardFormat.FL09, 60_000).hub(dev.firmwareLine());
        file.put(CardFormat.H_PIPELINE, Integer.toString(pipeline));
        if (CardFormat.FL09_PART_D.equals(part)) {
            file.put(CardFormat.H_IN_VIEW_DEG, String.format(Locale.US, "%.1f", TurnSweep.IN_VIEW_DEG));
        }
        rows = file.rows();
        screen.file(file.name());
        if (!ll.present()) {
            note = "No Limelight (limelight): nothing to measure";
            done = true;
        }
        if (CardFormat.FL09_PART_D.equals(part)
                && (dev.pinpoint == null || dev.imu == null || !dev.imuOk() || !dev.driveReady())) {
            note = "Part d needs the Pinpoint, the hub IMU, and all four drive motors: refused";
            done = true;
        }
    }

    @Override
    protected void onLoop(long nowNs) {
        if (done || !guard.running()) {
            return;
        }
        if (phaseStartNs == 0L) {
            phaseStartNs = nowNs;
        }
        switch (part) {
            case CardFormat.FL09_PART_A:
                frames(CardFormat.FL09_PART_A, 0.0, Double.NaN, Double.NaN);
                if (seconds(phaseStartNs, nowNs) >= PART_S) {
                    finish(CardFormat.H_END_DONE);
                }
                break;
            case CardFormat.FL09_PART_C:
                partC(nowNs);
                break;
            default:
                partD(nowNs);
                break;
        }
    }

    /** Records the new frame's rows, if any (part d: with the measured rate and the offset; NaN leaves them empty). */
    private void frames(String partName, double turnDps, double measuredDps, double offDeg) {
        if (!ll.poll()) {
            return;
        }
        LLResult r = ll.result();
        int n = ll.tagCount();
        for (int k = 0; k < Math.max(1, n); k++) {
            if (rows.row() < 0) {
                return;
            }
            rows.set(0, partName).set(1, turnDps).set(2, frameIndex).set(3, ll.readNs())
                    .set(4, r.getControlHubTimeStampNanos()).set(5, r.getCaptureLatency())
                    .set(6, r.getTargetingLatency()).set(7, (double) r.getStaleness()).set(8, ll.frameKey())
                    .set(9, n).set(13, r.isValid() ? 1L : 0L);
            if (!Double.isNaN(measuredDps)) {
                rows.set(14, measuredDps).set(15, offDeg);
            }
            if (n > 0) {
                LLResultTypes.FiducialResult t = ll.tag(k);
                rows.set(10, t.getFiducialId()).set(11, t.getTargetXDegrees()).set(12, t.getTargetYDegrees());
            } else {
                rows.set(10, CardFormat.FL09_NO_TAG);
            }
        }
        frameIndex++;
    }

    private void partC(long nowNs) {
        if (phase == 0) {
            guard.ask("Show exactly " + TAG_COUNTS[sub] + " tag" + (TAG_COUNTS[sub] == 1 ? "" : "s")
                    + " (cover the others with paper), then press A");
            phase = 1;
        } else if (phase == 1) {
            if (guard.answered()) {
                phase = 2;
                phaseStartNs = nowNs;
                frameIndex = 0;
            }
        } else {
            frames(CardFormat.FL09_PART_C + TAG_COUNTS[sub], 0.0, Double.NaN, Double.NaN);
            if (seconds(phaseStartNs, nowNs) >= PART_S) {
                sub++;
                phase = 0;
                if (sub >= TAG_COUNTS.length) {
                    finish(CardFormat.H_END_DONE);
                }
            }
        }
    }

    /** Reads the Pinpoint and the IMU and runs the AUTO-SPIN checks; false when the card stopped. */
    private boolean sense(long nowNs) {
        try {
            dev.pinpoint.update();
        } catch (Exception e) {
            halt("Pinpoint read failed: " + e.getClass().getSimpleName());
            return false;
        }
        boolean ready = dev.pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        double x = dev.pinpoint.getPosX(DistanceUnit.MM);
        double y = dev.pinpoint.getPosY(DistanceUnit.MM);
        pinpointHeading = dev.pinpoint.getHeading(AngleUnit.RADIANS);
        boolean ok = reads.accept(x, y, pinpointHeading, ready);
        // A never-moved Pinpoint reads exactly (0, 0, 0): its counts still feed the still check (m3 of the M2 review),
        // and (0, 0, 0) is a fault only once a non-zero read was seen.
        boolean zeroOnly = reads.last() == PinpointReadGuard.Reject.ZERO;
        sawNonZero |= ok;
        still.update(nowNs, dev.pinpoint.getEncoderX(), dev.pinpoint.getEncoderY(),
                PinpointReadGuard.countsUsable(reads.last()));
        imuYaw = dev.imuYawRad();
        imuRate = dev.imuYawRateDps();
        if (phase > 0) {
            if (!ok && !(zeroOnly && !sawNonZero)) {
                halt("bad Pinpoint read (" + reads.last() + ")");
                return false;
            }
            if (Double.isNaN(imuYaw) || Double.isInfinite(imuYaw) || Double.isNaN(imuRate)
                    || Double.isInfinite(imuRate)) {
                halt("hub IMU read failed while turning (" + (Double.isNaN(imuYaw) || Double.isInfinite(imuYaw)
                        ? "heading" : "rate") + ")");
                return false;
            }
            if (heading.updateWhileMoving(pinpointHeading, imuYaw)) {
                halt(heading.reason());
                return false;
            }
        } else if (heading.update(pinpointHeading, imuYaw)) {
            halt(heading.reason());
            return false;
        }
        return true;
    }

    private void partD(long nowNs) {
        if (!sense(nowNs)) {
            return;
        }
        switch (phase) {
            case 0: // hold still for the reference
                dev.turnRaw(0.0);
                if (still.still() && !Double.isNaN(imuYaw)) {
                    heading.reference(pinpointHeading, imuYaw);
                    yaw0 = imuYaw;
                    phase = 1;
                    phaseStartNs = nowNs;
                }
                return;
            case 1: // probe: which way and how fast the robot turns per unit power
                dev.turnRaw(guard.clamp(PROBE_POWER));
                if (seconds(phaseStartNs, nowNs) >= PROBE_S) {
                    dev.turnRaw(0.0);
                    double turned = Math.toDegrees(HeadingCheck.wrap(imuYaw - yaw0));
                    double dps = turned / PROBE_S;
                    String problem = TurnSweep.probeProblem(dps, PROBE_POWER);
                    if (problem != null) {
                        halt(problem);
                        return;
                    }
                    gainDpsPerPower = dps / PROBE_POWER;
                    file.put(CardFormat.H_PROBE_DPS_PER_POWER, String.format(Locale.US, "%.1f", gainDpsPerPower));
                    phase = 2;
                    phaseStartNs = nowNs;
                }
                return;
            case 2: // pause, then the next rate
                dev.turnRaw(0.0);
                if (seconds(phaseStartNs, nowNs) >= PAUSE_S) {
                    if (sub >= RATES.length) {
                        finish(CardFormat.H_END_DONE);
                        return;
                    }
                    nominalDps = RATES[sub];
                    sweep.newRate();
                    phase = 3;
                    phaseStartNs = nowNs;
                }
                return;
            default: { // sweep back and forth at the rate, inside the camera's view
                double off = Math.toDegrees(HeadingCheck.wrap(imuYaw - yaw0));
                double u = sweep.power(off, imuRate, nominalDps, gainDpsPerPower);
                if (Double.isNaN(u)) {
                    halt("part d: no usable IMU heading, rate, or probe gain");
                    return;
                }
                double cmd = guard.clamp(u);
                dev.turnRaw(cmd);
                if (guard.mustStop(nowNs, cmd, imuRate, TurnSweep.STALL_MIN_DPS)) {
                    return; // the guard zeroed every output
                }
                frames(CardFormat.FL09_PART_D, nominalDps, Math.abs(imuRate), off);
                if (seconds(phaseStartNs, nowNs) >= RATE_S) {
                    dev.turnRaw(0.0);
                    if (!sweep.reached(nominalDps, CardFormat.FL09_RATE_BAND)) {
                        notReached.append(notReached.length() == 0 ? "" : " ").append((int) nominalDps);
                    }
                    sub++;
                    phase = 2;
                    phaseStartNs = nowNs;
                }
            }
        }
    }

    private void finish(String how) {
        if (file == null || done && !result.isEmpty()) {
            return;
        }
        done = true;
        dev.zeroAll();
        ll.stop();
        file.put("frames", Long.toString(ll.frames()));
        file.put("headingWorstDeg", String.format(Locale.US, "%.2f", heading.worstDeg()));
        file.put("pinpointRejected", Long.toString(reads.rejected()));
        if (CardFormat.FL09_PART_D.equals(part)) {
            file.put("ratesNotReached", notReached.length() == 0 ? "none" : notReached.toString());
        }
        file.put(CardFormat.H_END, how);
        try {
            File out = file.write(part);
            result = "Wrote " + out.getName() + " (" + how + ")";
            screen.file(out.getName());
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
    }

    @Override
    protected void onGuardStop() {
        if (started() && file != null && result.isEmpty()) {
            finish("stopped: " + guard.stopReason());
        }
    }

    @Override
    protected void onStop() {
        if (started() && file != null && result.isEmpty()) {
            finish("stopped by the Driver Station");
        }
    }

    @Override
    protected void onScreen() {
        String p = started() ? part : PARTS[partPick];
        screen.line("Part (D-pad left/right): " + p + "   Pipeline (D-pad up/down): " + pipeline);
        screen.line("Limelight: " + (ll == null ? "?" : ll.state()));
        if (CardFormat.FL09_PART_D.equals(p)) {
            screen.line("Part d: floor, user present, 0.4 power; HeadingCheck and the stall stop active");
            screen.line(still.statusLine());
            screen.line(heading.statusLine());
            screen.line(reads.statusLine());
        }
        if (started()) {
            String step;
            if (CardFormat.FL09_PART_C.equals(part)) {
                step = "c: " + TAG_COUNTS[Math.min(sub, TAG_COUNTS.length - 1)] + " tags";
            } else if (CardFormat.FL09_PART_D.equals(part)) {
                step = phase == 0 ? "d: hold still for the reference" : phase == 1 ? "d: probe turn"
                        : String.format(Locale.US, "d: %d deg/s (fastest %.0f)", (int) nominalDps, sweep.bestDps());
            } else {
                step = "a: latency";
            }
            screen.step(step);
            screen.progress(ll.frames() + " frames");
        } else {
            screen.step("INIT: pick the part and pipeline, A, then START");
        }
        if (notReached.length() > 0) {
            screen.line("Rates not reached (deg/s): " + notReached + " (frames are filed by the rate reached)");
        }
        if (!note.isEmpty()) {
            screen.line(note);
        }
        if (!result.isEmpty()) {
            screen.line(result);
        }
    }
}
