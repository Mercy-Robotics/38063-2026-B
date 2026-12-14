package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.LimelightIO;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.LimelightOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code LimelightIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Limelight} record; outputs recorded, never sent. */
public final class LimelightIOReplay extends LogBackedIO implements LimelightIO {
    public LimelightIOReplay(ReplayParts parts) {
        super(parts, "Limelight", "Limelight");
    }

    @Override
    public void updateInputs(LimelightInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(LimelightOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
