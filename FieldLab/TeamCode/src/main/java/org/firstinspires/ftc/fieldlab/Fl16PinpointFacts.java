package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Pinpoint;

import java.io.File;
import java.util.Locale;

/**
 * FL-16 Pinpoint Facts (Read, robot on blocks, nothing driven; Hand steps; TEST-PLAN.md 8.4 FL-16 steps 1 to 8,
 * M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 3.3; under decision A10's rules):
 * <ol>
 *   <li>the firmware ({@code getDeviceVersion}), and CRC turned on if 3 or newer;</li>
 *   <li>20 {@code resetPosAndIMU} and 20 {@code recalibrateIMU}: command to READY, ms;</li>
 *   <li>after a {@code recalibrateIMU}, is the heading kept or set to 0 (5 trials);</li>
 *   <li>a position written while CALIBRATING: kept or dropped (5 trials);</li>
 *   <li>power cycle (the person unplugs the I2C cable for 2 s): synthetic test offsets read back kept or lost;</li>
 *   <li><b>the one deliberate zero while moving</b> (Hand): the person turns the pods by hand at a steady rate during a
 *       zero, then holds still: the hand rate and the heading drift after (3 trials). The screen says so;</li>
 *   <li>with CRC on, the cable pulled for about half a second: FAULT_BAD_READ seen, never (0, 0, 0)?;</li>
 *   <li>the hub IMU and Pinpoint heading drift over 30 s and 150 s still.</li>
 * </ol>
 * Every other zero waits for 1 s still ({@link StillCheck}). Rows {@code step,trial,key,value} with the
 * {@code pinpointFacts} keys. Step 5's synthetic test offsets are replaced by the Pinpoint's own offsets (read before
 * step 5) when the card ends; after step 6's three deliberate zeros, the card recalibrates once still before step 7.
 */
@TeleOp(name = "FL-16 Pinpoint Facts", group = "FieldLab")
public class Fl16PinpointFacts extends FieldLabOpMode {
    static final int CRC_MIN_FIRMWARE = 3;
    static final int ZERO_TRIALS = 20;
    static final int HEADING_TRIALS = 5;
    static final int HAND_TRIALS = 3;
    static final double READY_TIMEOUT_S = 10.0;
    static final double CALIBRATING_WAIT_S = 0.5;
    static final double TOLERANCE_DEG = 5.0;
    static final double TOLERANCE_MM = 5.0;
    /** Synthetic test values (not robot measurements) for steps 3 to 5. */
    static final double TEST_HEADING_DEG = 90.0;
    static final double TEST_X_MM = 100.0;
    static final double TEST_X_OFFSET_MM = 12.0;
    static final double TEST_Y_OFFSET_MM = -34.0;
    /** The hand-turning window before the zero (the rate is measured over it) [est]. */
    static final double HAND_MEASURE_S = 3.0;
    static final double DRIFT_S = 10.0;
    static final double CRC_EXTRA_S = 2.0;
    static final double[] DRIFT_MARKS_S = {30.0, 150.0};

    private CardFile file;
    private CsvTable.Writer rows;
    private final StillCheck still = new StillCheck();
    private int step = 1;
    private int trial;
    private int phase;
    private long t0;
    private long t1;
    private boolean sawCalibrating;
    private boolean crcOn;
    private boolean done;
    private String result = "";
    private String note = "";
    private double a;
    private double b;
    private int encX0;
    private long badReads;
    private long zeroPoses;
    private long crcReads;
    private boolean moved;
    private boolean offsetsSaved;
    private double origXOffsetMm;
    private double origYOffsetMm;

    // the latest Pinpoint read
    private GoBildaPinpointDriver.DeviceStatus status;
    private double xMm;
    private double headingDeg;
    private int encX;
    private int encY;

    @Override
    protected String card() {
        return "FL-16 Pinpoint Facts";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected FieldLabGuard.Place place() {
        return FieldLabGuard.Place.BLOCKS;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onStart() {
        file = CardFile.open(CardFormat.FL16, 2_000).hub(dev.firmwareLine());
        rows = file.rows();
        screen.file(file.name());
        if (dev.pinpoint == null) {
            note = "No Pinpoint (pinpoint): nothing to measure";
            done = true;
        }
    }

    private void row(int s, int t, String key, String value) {
        if (rows.row() >= 0) {
            rows.set(0, s).set(1, t).set(2, key).set(3, value);
        }
    }

    private static String fmt(double v) {
        return String.format(Locale.US, "%.3f", v);
    }

    /** One Pinpoint read into the fields; false when the read failed or was rejected. */
    private boolean read(long nowNs) {
        try {
            dev.pinpoint.update();
            status = dev.pinpoint.getDeviceStatus();
            xMm = dev.pinpoint.getPosX(DistanceUnit.MM);
            double y = dev.pinpoint.getPosY(DistanceUnit.MM);
            double h = dev.pinpoint.getHeading(AngleUnit.RADIANS);
            headingDeg = Math.toDegrees(h);
            encX = dev.pinpoint.getEncoderX();
            encY = dev.pinpoint.getEncoderY();
            boolean ok = reads.accept(xMm, y, h);
            // A just-zeroed, still Pinpoint reads exactly (0, 0, 0): its counts are still good for the still check.
            still.update(nowNs, encX, encY, PinpointReadGuard.countsUsable(reads.last()) && ready());
            return ok;
        } catch (Exception e) {
            status = null;
            still.update(nowNs, 0, 0, false);
            return false;
        }
    }

    private boolean ready() {
        return status == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    @Override
    protected void onLoop(long nowNs) {
        if (done || !guard.running()) {
            return;
        }
        read(nowNs);
        try {
            switch (step) {
                case 1:
                    step1();
                    break;
                case 2:
                    step2(nowNs);
                    break;
                case 3:
                    step3(nowNs);
                    break;
                case 4:
                    step4(nowNs);
                    break;
                case 5:
                    step5(nowNs);
                    break;
                case 6:
                    step6(nowNs);
                    break;
                case 7:
                    step7(nowNs);
                    break;
                case 8:
                    step8(nowNs);
                    break;
                default:
                    finish(CardFormat.H_END_DONE);
                    break;
            }
        } catch (Exception e) {
            row(step, trial, CardFormat.FL16_ERROR, e.getClass().getSimpleName());
            next();
        }
    }

    private void next() {
        step++;
        trial = 0;
        phase = 0;
    }

    private void step1() {
        int v = dev.pinpointFirmware();
        row(1, 0, Pinpoint.FIRMWARE, Integer.toString(v));
        if (v >= CRC_MIN_FIRMWARE) {
            dev.pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
            crcOn = true;
        }
        row(1, 0, Pinpoint.CRC_ON, Boolean.toString(crcOn));
        next();
    }

    /**
     * Waits for a zero command to finish: a non-READY status within 0.5 s, then READY. Returns the ms from the command
     * to READY, -1 while waiting, or -2 on a timeout.
     */
    private double waitZero(long nowNs) {
        if (!ready()) {
            sawCalibrating = true;
        }
        double s = seconds(t0, nowNs);
        if (sawCalibrating && ready()) {
            return s * 1000.0;
        }
        if (!sawCalibrating && s >= CALIBRATING_WAIT_S && ready()) {
            return s * 1000.0; // READY all along: recorded with a note
        }
        return s >= READY_TIMEOUT_S ? -2.0 : -1.0;
    }

    private void command(boolean reset, long nowNs) {
        if (reset) {
            dev.pinpoint.resetPosAndIMU();
        } else {
            dev.pinpoint.recalibrateIMU();
        }
        t0 = nowNs;
        sawCalibrating = false;
        still.reset();
    }

    private void step2(long nowNs) {
        boolean reset = trial < ZERO_TRIALS;
        int t = reset ? trial : trial - ZERO_TRIALS;
        String key = reset ? Pinpoint.RESET_MS : Pinpoint.RECALIBRATE_MS;
        if (phase == 0) {
            if (still.still()) {
                command(reset, nowNs);
                phase = 1;
            }
            return;
        }
        double ms = waitZero(nowNs);
        if (ms == -1.0) {
            return;
        }
        row(2, t, key, ms < 0 ? CardFormat.FL16_TIMEOUT
                : fmt(ms) + (sawCalibrating ? "" : " " + CardFormat.FL16_NO_CALIBRATING_SEEN));
        trial++;
        phase = 0;
        if (trial >= 2 * ZERO_TRIALS) {
            next();
        }
    }

    private void step3(long nowNs) {
        switch (phase) {
            case 0:
                dev.pinpoint.setPosition(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, TEST_HEADING_DEG));
                t1 = nowNs;
                phase = 1;
                return;
            case 1:
                if (seconds(t1, nowNs) >= 0.2 && still.still()) {
                    a = headingDeg;
                    command(false, nowNs);
                    phase = 2;
                }
                return;
            default: {
                double ms = waitZero(nowNs);
                if (ms == -1.0) {
                    return;
                }
                String how;
                if (ms < 0) {
                    how = CardFormat.FL16_TIMEOUT;
                } else if (Math.abs(headingDeg - a) < TOLERANCE_DEG) {
                    how = Pinpoint.KEPT;
                } else if (Math.abs(headingDeg) < TOLERANCE_DEG) {
                    how = Pinpoint.ZEROED;
                } else {
                    how = "other " + fmt(headingDeg);
                }
                row(3, trial, Pinpoint.HEADING_AFTER_RECALIBRATE, how);
                trial++;
                phase = 0;
                if (trial >= HEADING_TRIALS) {
                    next();
                }
            }
        }
    }

    private void step4(long nowNs) {
        switch (phase) {
            case 0:
                if (still.still()) {
                    command(false, nowNs);
                    // Written in the same loop as the command: the Pinpoint is calibrating now.
                    dev.pinpoint.setPosition(new Pose2D(DistanceUnit.MM, TEST_X_MM, 0, AngleUnit.DEGREES, 0));
                    dev.pinpoint.update();
                    row(4, trial, CardFormat.FL16_STATUS_AT_WRITE, String.valueOf(dev.pinpoint.getDeviceStatus()));
                    phase = 1;
                }
                return;
            default: {
                double ms = waitZero(nowNs);
                if (ms == -1.0) {
                    return;
                }
                String how;
                if (ms < 0) {
                    how = CardFormat.FL16_TIMEOUT;
                } else if (Math.abs(xMm - TEST_X_MM) < TOLERANCE_MM) {
                    how = Pinpoint.KEPT;
                } else if (Math.abs(xMm) < TOLERANCE_MM) {
                    how = Pinpoint.DROPPED;
                } else {
                    how = "other " + fmt(xMm);
                }
                row(4, trial, Pinpoint.WRITE_DURING_CALIBRATING, how);
                trial++;
                phase = 0;
                if (trial >= HEADING_TRIALS) {
                    next();
                }
            }
        }
    }

    private void step5(long nowNs) {
        switch (phase) {
            case 0:
                // Keep the offsets the Pinpoint had, so finish() puts them back (the test values never stay behind).
                origXOffsetMm = dev.pinpoint.getXOffset(DistanceUnit.MM);
                origYOffsetMm = dev.pinpoint.getYOffset(DistanceUnit.MM);
                offsetsSaved = true;
                dev.pinpoint.setOffsets(TEST_X_OFFSET_MM, TEST_Y_OFFSET_MM, DistanceUnit.MM);
                a = dev.pinpoint.getXOffset(DistanceUnit.MM);
                b = dev.pinpoint.getYOffset(DistanceUnit.MM);
                row(5, 0, CardFormat.FL16_X_OFFSET_BEFORE, fmt(a));
                row(5, 0, CardFormat.FL16_Y_OFFSET_BEFORE, fmt(b));
                row(5, 0, CardFormat.FL16_YAW_SCALAR_BEFORE, fmt(dev.pinpoint.getYawScalar()));
                guard.ask("Step 5: unplug the Pinpoint's I2C cable for about 2 s, plug it back, then press A");
                phase = 1;
                return;
            case 1:
                if (guard.answered()) {
                    t0 = nowNs;
                    phase = 2;
                }
                return;
            default:
                if (ready() || seconds(t0, nowNs) >= READY_TIMEOUT_S) {
                    double x = dev.pinpoint.getXOffset(DistanceUnit.MM);
                    double y = dev.pinpoint.getYOffset(DistanceUnit.MM);
                    row(5, 0, CardFormat.FL16_X_OFFSET_AFTER, fmt(x));
                    row(5, 0, CardFormat.FL16_Y_OFFSET_AFTER, fmt(y));
                    row(5, 0, CardFormat.FL16_YAW_SCALAR_AFTER, fmt(dev.pinpoint.getYawScalar()));
                    boolean kept = Math.abs(x - a) < 0.1 && Math.abs(y - b) < 0.1;
                    row(5, 0, Pinpoint.AFTER_POWER_CYCLE, ready() ? (kept ? Pinpoint.SETTINGS_KEPT
                            : Pinpoint.SETTINGS_LOST) : "notReady");
                    next();
                }
        }
    }

    private void step6(long nowNs) {
        switch (phase) {
            case 0:
                guard.ask("Step 6, THE ONE DELIBERATE ZERO WHILE MOVING: turn the odometry pods by hand at a steady "
                        + "speed, then press A and keep turning");
                phase = 1;
                return;
            case 1:
                if (guard.answered()) {
                    t1 = nowNs;
                    encX0 = encX;
                    phase = 2;
                }
                return;
            case 2:
                if (seconds(t1, nowNs) >= HAND_MEASURE_S) {
                    double rate = (encX - encX0) / seconds(t1, nowNs);
                    row(6, trial, CardFormat.FL16_HAND_RATE_TICKS_PER_S, fmt(rate));
                    // Deliberately not gated by StillCheck: this step measures a zero taken while moving.
                    command(true, nowNs);
                    phase = 3;
                }
                return;
            case 3: {
                double ms = waitZero(nowNs);
                if (ms == -1.0) {
                    return;
                }
                row(6, trial, CardFormat.FL16_ZERO_MS, ms < 0 ? CardFormat.FL16_TIMEOUT : fmt(ms));
                guard.ask("Stop turning and hold the robot still, then press A");
                phase = 4;
                return;
            }
            case 4:
                if (guard.answered()) {
                    t1 = nowNs;
                    phase = 5;
                }
                return;
            case 5:
                if (seconds(t1, nowNs) >= 1.0) {
                    a = headingDeg;
                    row(6, trial, CardFormat.FL16_HEADING_AT_STILL_DEG, fmt(a));
                    t1 = nowNs;
                    phase = 6;
                }
                return;
            case 6:
                if (seconds(t1, nowNs) >= DRIFT_S) {
                    double drift = wrapDeg(headingDeg - a) / DRIFT_S;
                    row(6, trial, CardFormat.FL16_DRIFT_DEG_PER_S, fmt(drift));
                    trial++;
                    phase = trial >= HAND_TRIALS ? 7 : 0;
                }
                return;
            case 7: // undo the deliberate bad zero: recalibrate once still (AUTO-SPIN rule), before steps 7 and 8
                if (still.still()) {
                    command(false, nowNs);
                    phase = 8;
                }
                return;
            default:
                if (waitZero(nowNs) != -1.0) {
                    next();
                }
        }
    }

    /** A heading difference in degrees, wrapped to [-180, 180). */
    private static double wrapDeg(double deg) {
        return Math.toDegrees(HeadingCheck.wrap(Math.toRadians(deg)));
    }

    private void step7(long nowNs) {
        switch (phase) {
            case 0:
                if (!crcOn) {
                    row(7, 0, Pinpoint.UNPLUG_WITH_CRC, "skipped: CRC off (firmware under 3)");
                    next();
                    return;
                }
                // Step 5's power cycle may have reset the error detection setting: turn CRC on again.
                dev.pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
                badReads = 0;
                zeroPoses = 0;
                crcReads = 0;
                guard.ask("Step 7: pull the Pinpoint cable and plug it back as fast as you can (about half a second), "
                        + "then press A");
                phase = 1;
                return;
            case 1:
            case 2:
                crcReads++;
                if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
                    badReads++;
                }
                if (reads.last() == PinpointReadGuard.Reject.ZERO) {
                    zeroPoses++;
                }
                if (phase == 1 && guard.answered()) {
                    t1 = nowNs;
                    phase = 2;
                } else if (phase == 2 && seconds(t1, nowNs) >= CRC_EXTRA_S) {
                    row(7, 0, Pinpoint.BAD_READ_FAULT, Long.toString(badReads));
                    row(7, 0, Pinpoint.ZERO_POSE, Long.toString(zeroPoses));
                    row(7, 0, CardFormat.FL16_READS, Long.toString(crcReads));
                    next();
                }
                return;
            default:
                next();
        }
    }

    private void step8(long nowNs) {
        if (phase == 0) {
            if (still.still()) {
                a = Math.toDegrees(dev.imuYawRad());
                b = headingDeg;
                t1 = nowNs;
                moved = false;
                phase = 1;
            }
            return;
        }
        if (!still.still() && seconds(t1, nowNs) > StillCheck.STILL_S) {
            moved = true;
        }
        int mark = phase - 1;
        if (mark < DRIFT_MARKS_S.length && seconds(t1, nowNs) >= DRIFT_MARKS_S[mark]) {
            String key = mark == 0 ? Pinpoint.S30 : Pinpoint.S150;
            double imu = Math.toDegrees(HeadingCheck.wrap(Math.toRadians(Math.toDegrees(dev.imuYawRad()) - a)));
            row(8, 0, Pinpoint.IMU_DRIFT_DEG + "." + key, fmt(imu));
            row(8, 0, CardFormat.FL16_PINPOINT_DRIFT_DEG + "." + key, fmt(wrapDeg(headingDeg - b)));
            phase++;
            if (phase - 1 >= DRIFT_MARKS_S.length) {
                row(8, 0, CardFormat.FL16_MOVED, Boolean.toString(moved));
                next();
            }
        }
    }

    private void finish(String how) {
        if (file == null || !result.isEmpty()) {
            return;
        }
        done = true;
        if (offsetsSaved) {
            try {
                dev.pinpoint.setOffsets(origXOffsetMm, origYOffsetMm, DistanceUnit.MM);
                file.put("offsetsRestored", "true");
            } catch (Exception e) {
                file.put("offsetsRestored", "false (" + e.getClass().getSimpleName() + ")");
            }
        }
        file.put("pinpointRejected", Long.toString(reads.rejected()));
        file.put(CardFormat.H_END, how);
        try {
            File out = file.write(how.equals(CardFormat.H_END_DONE) ? "all" : "partial");
            result = "Wrote " + out.getName() + " (" + how + ")";
            screen.file(out.getName());
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
    }

    @Override
    protected void onGuardStop() {
        if (started()) {
            finish("stopped: " + guard.stopReason());
        }
    }

    @Override
    protected void onStop() {
        if (started()) {
            finish("stopped at step " + step);
        }
    }

    @Override
    protected void onScreen() {
        if (!started()) {
            screen.step("INIT: confirm blocks with A, then START; nothing is driven");
        } else {
            screen.step(step <= 8 ? "step " + step + " of 8" : "done");
            screen.progress(progress());
            screen.line("Pinpoint " + status + String.format(Locale.US, ", heading %.1f deg, X pod %d", headingDeg,
                    encX));
            screen.line(still.statusLine());
            screen.line(reads.statusLine());
            if (step == 6) {
                screen.line("STEP 6 IS THE ONE DELIBERATE ZERO WHILE MOVING (on purpose, not a fault)");
            }
        }
        if (!note.isEmpty()) {
            screen.line(note);
        }
        if (!result.isEmpty()) {
            screen.line(result);
        }
    }

    private String progress() {
        switch (step) {
            case 2:
                return (trial < ZERO_TRIALS ? "reset " + (trial + 1) : "recalibrate " + (trial - ZERO_TRIALS + 1))
                        + " of " + ZERO_TRIALS + (phase == 0 ? " (waiting for 1 s still)" : "");
            case 3:
            case 4:
                return "trial " + (trial + 1) + " of " + HEADING_TRIALS;
            case 6:
                if (phase >= 7) {
                    return "hold still: recalibrating after the deliberate zeros" + (phase == 7 ? " (waiting for 1 s"
                            + " still)" : "");
                }
                if (phase == 2) {
                    return String.format(Locale.US, "hand trial %d of %d: keep turning, zero in %.1f s", trial + 1,
                            HAND_TRIALS, Math.max(0.0, HAND_MEASURE_S - seconds(t1, System.nanoTime())));
                }
                return "hand trial " + (trial + 1) + " of " + HAND_TRIALS + (phase >= 5 ? ": hold still" : "");
            case 8:
                return phase == 0 ? "waiting for 1 s still" : String.format(Locale.US, "%.0f of %.0f s still",
                        seconds(t1, System.nanoTime()), DRIFT_MARKS_S[DRIFT_MARKS_S.length - 1]);
            default:
                return "";
        }
    }
}
