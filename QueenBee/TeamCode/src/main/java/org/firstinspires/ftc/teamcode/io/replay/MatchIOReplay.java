package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.MatchIO;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code MatchIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Match} record; no outputs. */
public final class MatchIOReplay extends LogBackedIO implements MatchIO {
    public MatchIOReplay(ReplayParts parts) {
        super(parts, "Match", null);
    }

    @Override
    public void updateInputs(MatchInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }
}
