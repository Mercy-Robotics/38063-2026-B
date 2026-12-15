package org.firstinspires.ftc.fieldlab;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Hive;

import java.util.Locale;
import java.util.TreeSet;

/**
 * FL-10 HIVE Tags (Read at each taped pose, nothing moves; TEST-PLAN.md 8.4 FL-10, M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md
 * 5.2). Declared keys: D-pad up and down pick the pose number, D-pad left red and right blue for the HIVE, LB and RB
 * the HIVE state ({@code audUp} or {@code rearUp}); A records 200 frames of every tag in view. In INIT, D-pad up and
 * down pick the Limelight pipeline instead (default 0). The screen shows the frames left and the tag ids seen. The file
 * is saved again after every pose (one run per session), so a crash loses at most one pose. Rows: the Limelight's
 * target pose in camera space ({@code camX..camZ} in m, {@code camRoll..camYaw} in deg; the axis convention is a
 * [VERIFY] item the tape check catches).
 */
@TeleOp(name = "FL-10 HIVE Tags", group = "FieldLab")
public class Fl10HiveTags extends FieldLabOpMode {
    public static final int FRAMES = 200;
    /**
     * Poses per HIVE state (FIELDLAB-RUNBOOK.md 5.2): 1 to 12 face the raised CELL, 13 to 15 the lowered CELL from the
     * other side (without them the lowered row, {@code rowFit.tagRowDown}, cannot be solved).
     */
    static final int MAX_POSE = 15;

    private int pipeline;
    private int pose = 1;
    private int hive;
    private int state;
    private LimelightFrames ll;
    private CardFile file;
    private CsvTable.Writer rows;
    private boolean recording;
    private int framesLeft;
    private int posesDone;
    private final TreeSet<Integer> seen = new TreeSet<>();
    private String lastIds = "";
    private String result = "";

    @Override
    protected String card() {
        return "FL-10 HIVE Tags";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected int keys() {
        return FieldLabGuard.DPAD | FieldLabGuard.LB | FieldLabGuard.RB;
    }

    @Override
    protected void onInit() {
        ll = new LimelightFrames(dev.limelight);
    }

    @Override
    protected void onInitLoop() {
        if (guard.pressed(FieldLabGuard.DPAD_UP)) {
            pipeline = Math.min(LimelightFrames.MAX_PIPELINE, pipeline + 1);
        }
        if (guard.pressed(FieldLabGuard.DPAD_DOWN)) {
            pipeline = Math.max(0, pipeline - 1);
        }
        keysCommon();
    }

    private void keysCommon() {
        if (guard.pressed(FieldLabGuard.DPAD_LEFT)) {
            hive = 0; // red: an explicit pick, so a double press never mislabels a pose
        }
        if (guard.pressed(FieldLabGuard.DPAD_RIGHT)) {
            hive = 1; // blue
        }
        if (guard.pressed(FieldLabGuard.LB)) {
            state = 0;
        }
        if (guard.pressed(FieldLabGuard.RB)) {
            state = 1;
        }
    }

    @Override
    protected void onStart() {
        ll.start(pipeline);
        file = CardFile.open(CardFormat.FL10, 60_000).hub(dev.firmwareLine());
        file.put(CardFormat.H_PIPELINE, Integer.toString(pipeline));
        rows = file.rows();
        screen.file(file.name());
    }

    @Override
    protected void onLoop(long nowNs) {
        if (!guard.running()) {
            return;
        }
        if (!recording) {
            if (guard.pressed(FieldLabGuard.DPAD_UP)) {
                pose = Math.min(MAX_POSE, pose + 1);
            }
            if (guard.pressed(FieldLabGuard.DPAD_DOWN)) {
                pose = Math.max(1, pose - 1);
            }
            keysCommon();
            if (guard.pressed(FieldLabGuard.A)) {
                if (!ll.present()) {
                    result = "No Limelight (limelight): nothing to record";
                    return;
                }
                recording = true;
                framesLeft = FRAMES;
                seen.clear();
                ll.poll(); // skip a frame that was already waiting
            }
            return;
        }
        if (!ll.poll()) {
            return;
        }
        int frame = FRAMES - framesLeft;
        int n = ll.tagCount();
        for (int k = 0; k < n; k++) {
            LLResultTypes.FiducialResult t = ll.tag(k);
            seen.add(t.getFiducialId());
            if (rows.row() < 0) {
                break;
            }
            rows.set(0, pose).set(1, Hive.HIVES[hive]).set(2, Hive.STATES[state]).set(3, frame).set(4, ll.readNs())
                    .set(5, ll.frameKey()).set(6, t.getFiducialId());
            Pose3D p = t.getTargetPoseCameraSpace();
            if (p != null) {
                rows.set(7, p.getPosition().toUnit(DistanceUnit.METER).x)
                        .set(8, p.getPosition().toUnit(DistanceUnit.METER).y)
                        .set(9, p.getPosition().toUnit(DistanceUnit.METER).z)
                        .set(10, p.getOrientation().getRoll(AngleUnit.DEGREES))
                        .set(11, p.getOrientation().getPitch(AngleUnit.DEGREES))
                        .set(12, p.getOrientation().getYaw(AngleUnit.DEGREES));
            }
        }
        framesLeft--;
        if (framesLeft <= 0) {
            recording = false;
            posesDone++;
            lastIds = seen.toString();
            try {
                file.save(CardFormat.FL10_MODE_POSES);
                result = String.format(Locale.US, "Pose %d done (%s, %s): ids %s; saved %s", pose, Hive.HIVES[hive],
                        Hive.STATES[state], lastIds, file.written().getName());
                screen.file(file.written().getName());
            } catch (Exception e) {
                result = "FILE NOT WRITTEN: " + e.getMessage();
            }
            pose = pose % MAX_POSE + 1;
        }
    }

    @Override
    protected void onStop() {
        ll.stop();
        if (file != null && rows.size() > 0) {
            try {
                file.save(CardFormat.FL10_MODE_POSES);
            } catch (Exception e) {
                result = "FILE NOT WRITTEN: " + e.getMessage();
            }
        }
    }

    @Override
    protected void onScreen() {
        if (!started()) {
            screen.step("INIT: pipeline with D-pad up/down (now " + pipeline + "), then START");
        } else {
            screen.step(recording ? "recording" : "place the robot, set the pose, then A");
        }
        screen.line(String.format(Locale.US, "Pose %d (D-pad up/down)   HIVE %s (D-pad left red, right blue)   State %s"
                + " (LB audUp, RB rearUp)", pose, Hive.HIVES[hive], Hive.STATES[state]));
        screen.line("Limelight: " + (ll == null ? "?" : ll.state()));
        if (recording) {
            screen.progress(framesLeft + " frames left; ids seen " + seen);
        } else {
            screen.progress(posesDone + " poses recorded");
        }
        if (!result.isEmpty()) {
            screen.line(result);
        }
    }
}
