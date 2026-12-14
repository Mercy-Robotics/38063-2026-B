package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.DriveInputs;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code DriveIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Drive} record; outputs recorded, never sent. */
public final class DriveIOReplay extends LogBackedIO implements DriveIO {
    public DriveIOReplay(ReplayParts parts) {
        super(parts, "Drive", "Drive");
    }

    @Override
    public void updateInputs(DriveInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(DriveOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
