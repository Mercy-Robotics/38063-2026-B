package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/** The log-backed {@code HubIO} (ARCHITECTURE.md 6.3): inputs from the logged {@code /Inputs/Hub} record; no outputs. */
public final class HubIOReplay extends LogBackedIO implements HubIO {
    public HubIOReplay(ReplayParts parts) {
        super(parts, "Hub", null);
    }

    @Override
    public void updateInputs(HubInputs in) {
        LogRecord r = loggedInput();
        if (r != null) {
            in.read(r);
        }
    }

    /** The bulk-cache clear of step 2: nothing to clear in replay (the logged inputs are already the bulk read). */
    @Override
    public void beginLoop(long loopIndex, double tS) {
    }
}
