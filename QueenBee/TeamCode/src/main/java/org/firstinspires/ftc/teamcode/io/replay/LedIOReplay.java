package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.LedIO;
import org.firstinspires.ftc.teamcode.io.LedInputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code LedIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Led} record; outputs recorded, never sent. */
public final class LedIOReplay extends LogBackedIO implements LedIO {
    public LedIOReplay(ReplayParts parts) {
        super(parts, "Led", "Led");
    }

    @Override
    public void updateInputs(LedInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    @Override
    public void applyOutputs(LedOutputs out) {
        out.write(beginOutput());
        endOutput();
    }
}
