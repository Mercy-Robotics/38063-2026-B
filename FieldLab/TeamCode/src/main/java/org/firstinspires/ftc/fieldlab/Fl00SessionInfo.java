package org.firstinspires.ftc.fieldlab;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.shared.fieldmath.CardFormat;
import org.firstinspires.ftc.shared.fieldmath.CsvTable;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * FL-00 Session Info (Read; M2-PLAN.md 4.3, FIELDLAB-RUNBOOK.md 2 step 6): the SDK version, both hubs' firmware, every
 * device of the FieldLab configuration present or not, the Pinpoint's firmware and status, the IMU status, and the hub
 * clock. Writes the FL-00 file at START. Nothing moves.
 */
@TeleOp(name = "FL-00 Session Info", group = "FieldLab")
public class Fl00SessionInfo extends FieldLabOpMode {
    private String result = "";

    @Override
    protected String card() {
        return "FL-00 Session Info";
    }

    @Override
    protected FieldLabGuard.Kind kind() {
        return FieldLabGuard.Kind.READ;
    }

    @Override
    protected boolean readsPinpoint() {
        return true;
    }

    @Override
    protected void onStart() {
        CardFile f = CardFile.open(CardFormat.FL00, 64).hub(dev.firmwareLine());
        CsvTable.Writer w = f.rows();
        for (String[] r : dev.presence()) {
            add(w, r[0], r[1], r[2], r[3]);
        }
        String clock = new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(new Date());
        add(w, "fieldlabBuild", "info", "true", FieldLabBuild.COMMIT);
        add(w, "hubFirmware", "info", "true", dev.firmwareLine());
        add(w, "pinpointFirmware", "info", dev.pinpoint != null ? "true" : "false",
                Integer.toString(dev.pinpointFirmware()));
        add(w, "pinpointStatus", "info", dev.pinpoint != null ? "true" : "false", dev.pinpointLine(reads));
        add(w, "imuStatus", "info", dev.imu != null ? "true" : "false", dev.imuLine());
        add(w, "hubClock", "info", "true", clock + " nanoTime=" + System.nanoTime());
        try {
            File out = f.write("all");
            result = "Wrote " + out.getName() + ". Copy the firmware lines into the session log.";
            screen.file(out.getName());
        } catch (Exception e) {
            result = "FILE NOT WRITTEN: " + e.getMessage();
        }
    }

    private static void add(CsvTable.Writer w, String device, String type, String present, String detail) {
        if (w.row() >= 0) {
            w.set(0, device).set(1, type).set(2, present).set(3, detail);
        }
    }

    @Override
    protected void onLoop(long nowNs) {
    }

    @Override
    protected void onScreen() {
        screen.step(started() ? "done" : "INIT: check the lines below, then START");
        screen.line("Hubs: " + dev.firmwareLine());
        if (started()) {
            screen.line(result);
            screen.line(dev.pinpointLine(reads));
            screen.line(dev.imuLine());
        }
        List<String[]> rows = dev.presence();
        StringBuilder missing = new StringBuilder();
        for (String[] r : rows) {
            if ("false".equals(r[2])) {
                missing.append(missing.length() == 0 ? "" : ", ").append(r[0]);
            }
        }
        screen.line("Missing: " + (missing.length() == 0 ? "none" : missing.toString()));
    }
}
