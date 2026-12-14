package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.LiftIO;
import org.firstinspires.ftc.teamcode.io.LiftInputs;
import org.firstinspires.ftc.teamcode.io.LiftOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code LiftIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Lift} record; outputs recorded, never sent. */
public final class LiftIOReplay extends LogBackedIO implements LiftIO {
    public LiftIOReplay(ReplayParts parts) {
        super(parts, "Lift", "Lift");
    }

    @Override
    public void updateInputs(LiftInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(LiftOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
