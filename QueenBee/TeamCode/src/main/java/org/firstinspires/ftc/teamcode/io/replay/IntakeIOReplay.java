package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.IntakeIO;
import org.firstinspires.ftc.teamcode.io.IntakeInputs;
import org.firstinspires.ftc.teamcode.io.IntakeOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code IntakeIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Intake} record; outputs recorded, never sent. */
public final class IntakeIOReplay extends LogBackedIO implements IntakeIO {
    public IntakeIOReplay(ReplayParts parts) {
        super(parts, "Intake", "Intake");
    }

    @Override
    public void updateInputs(IntakeInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(IntakeOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
